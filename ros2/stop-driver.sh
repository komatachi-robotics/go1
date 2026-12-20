#!/bin/sh
# Stops the driver. The robot LIES DOWN, then the motors go off.
exec docker stop -t 15 go1-driver
