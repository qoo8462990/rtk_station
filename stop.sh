#!/bin/bash
systemctl stop rtk_station
systemctl disable rtk_station
echo "rtk_station service stopped and disabled"
