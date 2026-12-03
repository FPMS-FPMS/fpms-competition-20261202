#!/usr/bin/env python3
"""
FPMS guard - shared plumbing for integrity, security, benchmark and update.

Pure stdlib, like the rest of the FPMS tooling, because on a 2-core laptop the
thing that checks the machine must not be the thing that slows it down.

THE FINDINGS CONTRACT
---------------------
fpms-monitor writes /run/fpms-monitor/status.json and `fpms why` renders
status["findings"], each entry being:

    {severity, title, explain, fix, cite}

severity is "critical" | "warning" | "info".  `cite` points at a note in
/usr/share/fpms/knowledge/ so the machine can say WHY it knows something.

Guard tools reuse this SHAPE so their output is already in the form `fpms why`
understands, and each entry carries a stable `id` for de-duplication.

They publish to /run/fpms/guard-findings.json.  Be precise about what that does
and does not mean today: NOTHING CURRENTLY READS THAT FILE.  fpms_monitor builds
its findings list from its own rule engine and does not merge ours.  So the file
is for `--json` consumers, the AI agent, and whoever is reading the machine -
and every tool also prints its findings to stdout, which is the path that
actually reaches a human right now.

Wiring the merge into fpms_monitor is a deliberate, separate change to a file
this package does not own, and it is NOT claimed here as done.

WHY A MANIFEST AND NOT JUST dpkg --verify
-----------------------------------------
`dpkg --verify` is authoritative for files owned by a package, and it is used
here for exactly that.  But the parts of this machine that matter most - the
FPMS tools in /usr/local, the configuration in /etc/fpms, the systemd units,
the knowledge base - belong to no package at all.  dpkg cannot see them.  The
manifest covers that gap.
"""

import hashlib
import json
import os
import shutil
import stat
import subprocess
import tempfile
import time

STATE_DIR = "/var/lib/fpms/guard"
RUN_DIR = "/run/fpms"
FINDINGS = os.path.join(RUN_DIR, "guard-findings.json")
KNOWLEDGE = "/usr/share/fpms/knowledge"

# Trees that define this machine's identity.  Order is stable so manifests
# diff cleanly.  Everything here is small; hashing it costs well under a second.
GUARDED = [
    "/etc/fpms",
    "/etc/systemd/system",
    "/etc/udev/rules.d",
    "/etc/modprobe.d",
    "/etc/modules-load.d",
    "/etc/sysctl.d",
    "/etc/security/limits.d",
    "/etc/NetworkManager/system-connections",
    "/usr/local/bin",
    "/usr/local/sbin",
    "/usr/local/lib/fpms",
    "/etc/default/grub",
    "/etc/fstab",
    "/etc/passwd",
    "/etc/group",
    "/etc/sudoers",
    "/etc/plymouth/plymouthd.conf",
]

# Hashing every byte of a 214 MB Claude binary on every pass is waste.  Above
# this size we record size+mtime only and say so, rather than pretending.
FULL_HASH_MAX = 32 * 1024 * 1024

C = {
    "bold": "\033[1m", "dim": "\033[2m", "red": "\033[31m", "yellow": "\033[33m",
    "green": "\033[32m", "cyan": "\033[36m", "off": "\033[0m",
}


def colour(name, text):
    if not os.isatty(1):
        return text
    return C.get(name, "") + text + C["off"]


def sev_label(sev):
    return {
        "critical": colour("red", "CRITICAL"),
        "warning": colour("yellow", "WARNING "),
        "info": colour("cyan", "INFO    "),
    }.get(sev, sev)


class Findings:
    """Collects findings and publishes them in the shape `fpms why` expects."""

    def __init__(self, source):
        self.source = source
        self.items = []

    def add(self, severity, title, explain, fix, cite=""):
        if severity not in ("critical", "warning", "info"):
            raise ValueError("bad severity: %s" % severity)
        # A stable id so a consumer can de-duplicate across passes. fpms_monitor
        # keys its own findings by "id"; without one here a naive merge KeyErrors.
        ident = "%s-%s" % (self.source,
                           hashlib.sha256(title.encode("utf-8")).hexdigest()[:8])
        self.items.append({
            "id": ident,
            "severity": severity,
            "title": title,
            "explain": explain,
            "fix": fix,
            "cite": cite,
            "source": self.source,
        })

    @property
    def worst(self):
        for s in ("critical", "warning", "info"):
            if any(i["severity"] == s for i in self.items):
                return s
        return None

    def print_all(self):
        if not self.items:
            print(colour("green", "  nothing wrong"))
            return
        for i in self.items:
            print()
            print("  %s  %s" % (sev_label(i["severity"]), colour("bold", i["title"])))
            for line in wrap(i["explain"], 74):
                print("      " + line)
            print("      %s %s" % (colour("bold", "fix:"), i["fix"]))
            if i["cite"]:
                print("      %s %s" % (colour("cyan", "why we know:"), i["cite"]))

    def publish(self):
        """Merge our findings into /run/fpms/guard-findings.json.

        Other guard tools keep their own entries, so writing integrity results
        must not erase security results.  Keyed by `source`.
        """
        try:
            os.makedirs(RUN_DIR, exist_ok=True)
        except OSError:
            return False
        existing = {}
        try:
            with open(FINDINGS) as fh:
                for entry in json.load(fh).get("findings", []):
                    existing.setdefault(entry.get("source", "?"), []).append(entry)
        except (OSError, ValueError):
            pass
        existing[self.source] = self.items
        out = {"updated": int(time.time()),
               "findings": [i for group in existing.values() for i in group]}
        return atomic_write_json(FINDINGS, out)


def wrap(text, width):
    words, line, out = text.split(), "", []
    for w in words:
        if line and len(line) + 1 + len(w) > width:
            out.append(line)
            line = w
        else:
            line = (line + " " + w).strip()
    if line:
        out.append(line)
    return out or [""]


def atomic_write_json(path, obj):
    """Write JSON so a power cut cannot leave a half-written state file.

    The rename is the atomic step; the fsync before it is what makes the
    rename meaningful on a machine whose root is a USB stick that gets yanked.
    """
    d = os.path.dirname(path) or "."
    try:
        os.makedirs(d, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".tmp-")
        try:
            with os.fdopen(fd, "w") as fh:
                json.dump(obj, fh, indent=1, sort_keys=True)
                fh.flush()
                os.fsync(fh.fileno())
            # mkstemp creates 0600 and os.replace PRESERVES that mode, so every
            # state file written here was root-only. These hold paths, hashes
            # and counts - no secrets - and three checks read them: an
            # unprivileged fpms-selftest reported "the integrity check is
            # blind", and fpms-secure silently stopped doing setuid-drift
            # detection, which is a false green on its anti-persistence check.
            os.chmod(tmp, 0o644)
            os.replace(tmp, path)
            # Fsync the directory so the rename itself is durable across a power
            # cut. This is best-effort ON PURPOSE: the rename has already
            # succeeded by this point, so a platform or filesystem that refuses
            # to fsync a directory must not make a successful write report
            # failure. Callers use the return value to decide whether to warn.
            try:
                dirfd = os.open(d, os.O_RDONLY)
                try:
                    os.fsync(dirfd)
                finally:
                    os.close(dirfd)
            except OSError:
                pass
            return True
        except Exception:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
    except OSError:
        return False


def atomic_write_text(path, text, backup_suffix=None, validate=None):
    """Replace a text file atomically, with an optional backup and validation.

    This exists because /etc/fstab decides whether the machine boots, and root
    is a USB stick that gets yanked. A truncating in-place `open(path,'w')`
    leaves a zero-length fstab if power is lost mid-write, and that is an
    unbootable machine with no obvious cause.

    Sequence: write a tempfile in the SAME directory (so os.replace is a rename,
    not a copy), flush, fsync the file, optionally hand the candidate path to
    `validate` and refuse on failure, back up the current file, os.replace, then
    fsync the directory so the rename itself is durable.

    Returns (ok, message).
    """
    d = os.path.dirname(path) or "."
    tmp = None
    try:
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".fpms-tmp-")
        with os.fdopen(fd, "w") as fh:
            fh.write(text)
            fh.flush()
            os.fsync(fh.fileno())
        if validate is not None:
            ok, why = validate(tmp)
            if not ok:
                os.unlink(tmp)
                return False, "candidate rejected by validation: %s" % why
        if backup_suffix and os.path.exists(path):
            try:
                shutil.copy2(path, path + backup_suffix)
            except OSError as exc:
                os.unlink(tmp)
                return False, "could not write backup %s: %s" % (path + backup_suffix, exc)
        # Preserve the mode of the file being replaced. This used to chmod
        # unconditionally to 0644, so using this helper on a 0600 or 0440 file
        # would silently widen it - a loaded gun aimed at anything sensitive.
        # 0644 remains the default only for a file that does not exist yet.
        try:
            os.chmod(tmp, stat.S_IMODE(os.stat(path).st_mode))
        except OSError:
            os.chmod(tmp, 0o644)
        os.replace(tmp, path)
        tmp = None
        try:
            dirfd = os.open(d, os.O_RDONLY)
            try:
                os.fsync(dirfd)
            finally:
                os.close(dirfd)
        except OSError:
            pass
        return True, "ok"
    except OSError as exc:
        if tmp:
            try:
                os.unlink(tmp)
            except OSError:
                pass
        return False, str(exc)


def parse_fstab(text):
    """-> list of (raw_line, fields or None). None means blank or comment.

    Substring matching against fstab is how you delete the wrong line. Every
    caller must compare tokenised FIELDS, never `path in line`.
    """
    out = []
    for raw in text.splitlines():
        s = raw.strip()
        if not s or s.startswith("#"):
            out.append((raw, None))
        else:
            out.append((raw, s.split()))
    return out


def validate_fstab(candidate_path):
    """Refuse to install an fstab that findmnt cannot parse."""
    if not have("findmnt"):
        # No validator available: do a minimal structural check ourselves
        # rather than silently accepting anything.
        try:
            with open(candidate_path) as fh:
                for raw in fh:
                    s = raw.strip()
                    if not s or s.startswith("#"):
                        continue
                    if len(s.split()) < 4:
                        return False, "malformed line: %r" % s[:60]
        except OSError as exc:
            return False, str(exc)
        return True, "structural check only (findmnt absent)"
    rc, out, err = sh(["findmnt", "--verify", "--tab-file", candidate_path], timeout=30)
    if rc != 0:
        return False, (err or out).strip()[:200]
    return True, "findmnt --verify clean"


def meminfo_kb(field):
    """One field from /proc/meminfo, in kB. 0 if it cannot be read.

    Callers that are about to make memory UNRECLAIMABLE need this, and they
    need it to fail closed: a 0 here must be treated as "I do not know", never
    as "there is no memory pressure".
    """
    try:
        with open("/proc/meminfo") as fh:
            for line in fh:
                k, _, rest = line.partition(":")
                if k == field:
                    return int(rest.split()[0])
    except (OSError, ValueError, IndexError):
        pass
    return 0


def json_unreadable(path):
    """True if the file exists but THIS user cannot read it.

    read_json returns its default for both "absent" and "refused", which makes
    a permissions problem look identical to a missing baseline - and the advice
    printed for a missing baseline (re-take it) does nothing about a
    permissions problem.
    """
    if not os.path.exists(path):
        return False
    return not os.access(path, os.R_OK)


def read_json(path, default=None):
    try:
        with open(path) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return default


def sh(args, timeout=30):
    """Run a command, returning (rc, stdout, stderr). Never raises."""
    try:
        p = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout, p.stderr
    except FileNotFoundError:
        return 127, "", "not found: %s" % args[0]
    except subprocess.TimeoutExpired:
        return 124, "", "timeout"
    except Exception as exc:
        return 1, "", str(exc)


def have(cmd):
    """Find an executable, including the sbin dirs a normal user cannot see.

    MEASURED on the real machine: fpms-selftest reported "dumpe2fs not
    installed" while /sbin/dumpe2fs existed and e2fsprogs was installed. The
    cause is that Debian keeps /usr/local/sbin, /usr/sbin and /sbin off an
    unprivileged user's PATH, and this searched $PATH alone - so every
    admin tool looked absent to any run that was not root, and the check that
    exists to read the ext4 error counter quietly reported it could not.
    A tool that says "not installed" about an installed tool is worse than one
    that says nothing.
    """
    seen = os.environ.get("PATH", "/usr/bin:/bin").split(":")
    for extra in ("/usr/local/sbin", "/usr/sbin", "/sbin"):
        if extra not in seen:
            seen.append(extra)
    for d in seen:
        p = os.path.join(d, cmd)
        if os.path.isfile(p) and os.access(p, os.X_OK):
            return p
    return None


def read_text(path, default=""):
    try:
        with open(path, errors="replace") as fh:
            return fh.read().strip()
    except OSError:
        return default


# Bumped whenever a manifest entry gains or changes a field. compare_manifest
# tolerates an older manifest; cmd_verify says so and asks for a re-baseline.
MANIFEST_FORMAT = 2


def hash_file(path):
    """(digest, size, mode, mtime). digest is "" for very large files.

    Returns None for anything that is not a regular file - sockets, devices and
    dangling symlinks are recorded by type instead, not hashed.
    """
    try:
        st = os.lstat(path)
    except OSError:
        return None
    if os.path.islink(path):
        try:
            return ("link:" + os.readlink(path), 0, st.st_mode,
                    int(st.st_mtime), st.st_uid, st.st_gid)
        except OSError:
            return None
    if not os.path.isfile(path):
        return None
    if st.st_size > FULL_HASH_MAX:
        # MEASURED 2026-08-31: the old pseudo-digest was the literal string
        # "large:<size>", so the whole comparison for a big file was
        # size == size. Replacing a 40 MB binary with completely different
        # content of the same length was reported as no drift at all. The one
        # guarded path where that matters most is /usr/local/bin/claude, a
        # ~214 MB binary - defeatable with `truncate -s`.
        #
        # Hashing 214 MB off a USB stick on every daily check is the cost this
        # avoided, so sample instead of skipping: head, tail and the midpoint,
        # plus the exact size. Cheap, bounded, and no longer forgeable by
        # padding to length.
        h = hashlib.sha256()
        h.update(b"%d" % st.st_size)
        try:
            with open(path, "rb") as fh:
                h.update(fh.read(1 << 20))
                fh.seek(st.st_size // 2)
                h.update(fh.read(1 << 20))
                fh.seek(max(0, st.st_size - (1 << 20)))
                h.update(fh.read(1 << 20))
        except OSError:
            return None
        return ("large:%d:%s" % (st.st_size, h.hexdigest()[:32]),
                st.st_size, st.st_mode, int(st.st_mtime), st.st_uid, st.st_gid)
    h = hashlib.sha256()
    try:
        with open(path, "rb") as fh:
            while True:
                b = fh.read(1 << 20)
                if not b:
                    break
                h.update(b)
    except OSError:
        return None
    return (h.hexdigest(), st.st_size, st.st_mode, int(st.st_mtime),
            st.st_uid, st.st_gid)


def walk_guarded(trees=None):
    """Yield every guarded path, deterministically ordered."""
    for root in (trees or GUARDED):
        if os.path.isfile(root) or os.path.islink(root):
            yield root
            continue
        if not os.path.isdir(root):
            continue
        for dirpath, dirnames, filenames in os.walk(root):
            if "__pycache__" in dirnames:
                dirnames.remove("__pycache__")
            dirnames.sort()
            for name in sorted(filenames):
                yield os.path.join(dirpath, name)


def build_manifest(trees=None):
    entries = {}
    skipped = []
    for path in walk_guarded(trees):
        rec = hash_file(path)
        if rec is None:
            skipped.append(path)
            continue
        digest, size, mode, mtime, uid, gid = rec
        entries[path] = {"sha256": digest, "size": size,
                         "mode": oct(mode & 0o7777), "mtime": mtime,
                         "uid": uid, "gid": gid}
    # Stamp the format so a baseline from an older layout can be recognised
    # and re-taken deliberately, rather than producing drift for every file.
    return {"format": MANIFEST_FORMAT, "created": int(time.time()),
            "count": len(entries), "skipped": skipped, "entries": entries}


def short_digest(d):
    """A digest fragment that actually distinguishes two values.

    Truncating to 12 characters printed "large:419430 -> large:419430" for a
    big file: the size prefix is identical on both sides and the part that
    differs was cut off, so the operator was shown a change with no evidence
    of it. Show the tail for those.
    """
    if d.startswith("large:"):
        return "large:.." + d[-8:]
    if d.startswith("link:"):
        # [:24] left 19 characters after the prefix - exactly the length of
        # "/etc/systemd/system", so every symlink in the largest guarded tree
        # rendered as the identical string and a repointed unit showed
        # "link:/etc/systemd/system -> link:/etc/systemd/system". The
        # discriminating part of a symlink target is its END.
        return d if len(d) <= 28 else ("link:.." + d[-21:])
    return d[:12]


def compare_manifest(old, new):
    """-> (changed, added, removed). changed lists dicts describing the drift."""
    oe, ne = old.get("entries", {}), new.get("entries", {})
    added = sorted(set(ne) - set(oe))
    removed = sorted(set(oe) - set(ne))
    changed = []
    for path in sorted(set(oe) & set(ne)):
        a, b = oe[path], ne[path]
        why = []
        if a["sha256"] != b["sha256"]:
            why.append("contents")
        if a["mode"] != b["mode"]:
            why.append("mode %s->%s" % (a["mode"], b["mode"]))
        # Ownership drift changes nothing about contents or mode, but
        # `chown aryan /usr/local/sbin/fpms-secure` hands a sudo-capable user a
        # file that systemd runs as root. dpkg --verify cannot see it either:
        # nothing under /usr/local is packaged.
        # size and mtime were both recorded by build_manifest and then never
        # read. That is nearly free evidence being thrown away, and it matters
        # most exactly where the digest is weakest: a "large:" entry samples
        # only the head, middle and tail, so a patch in one of the gaps is
        # invisible to the hash - but it cannot avoid moving mtime.
        if a.get("size") != b.get("size"):
            why.append("size %s->%s" % (a.get("size"), b.get("size")))
        elif a.get("mtime") != b.get("mtime") and str(a.get("sha256", "")).startswith("large:"):
            why.append("mtime %s->%s (large file: contents are sampled, not "
                       "fully hashed)" % (a.get("mtime"), b.get("mtime")))
        # Only compare ownership when BOTH sides recorded it. A baseline taken
        # before uid/gid existed has neither key, so (None, None) != (0, 0)
        # would fire for every single guarded path and drown a real change in
        # hundreds of lines of "owner None:None->0:0".
        if ("uid" in a and "uid" in b
                and (a.get("uid"), a.get("gid")) != (b.get("uid"), b.get("gid"))):
            why.append("owner %s:%s->%s:%s" % (a.get("uid"), a.get("gid"),
                                               b.get("uid"), b.get("gid")))
        if why:
            changed.append({"path": path, "why": ", ".join(why),
                            "was": short_digest(a["sha256"]),
                            "now": short_digest(b["sha256"])})
    return changed, added, removed
