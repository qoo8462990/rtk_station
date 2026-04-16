#!/bin/bash
cp /home/avilon/rtk_station/rtk_station.service /etc/systemd/system/
systemctl daemon-reload
systemctl enable rtk_station
systemctl start rtk_station
echo "rtk_station service deployed and started"
systemctl status rtk_station
