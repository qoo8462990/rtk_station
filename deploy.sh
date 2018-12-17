#! /bin/sh
sudo systemctl stop vision_landing_module.service
sudo systemctl stop ubx_to_gps_info.service
echo "copying services...."
sudo cp ./vision_landing_module.service /lib/systemd/system/vision_landing_module.service
sudo cp ./ubx_to_gps_info.service /lib/systemd/system/ubx_to_gps_info.service
sudo chmod 644 /lib/systemd/system/vision_landing_module.service
sudo chmod 644 /lib/systemd/system/ubx_to_gps_info.service
sudo systemctl daemon-reload
sudo systemctl enable vision_landing_module.service
sudo systemctl enable ubx_to_gps_info.service