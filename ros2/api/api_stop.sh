#!/bin/sh
# Stop the driver + API. The robot LIES DOWN, then the motors go off.
exec docker stop -t 15 go1-driver
