#!/bin/bash
cd /home/ubuntu/water/pio_water || exit 1
/home/ubuntu/.local/bin/pio run
echo "PIO_EXIT=$?"
