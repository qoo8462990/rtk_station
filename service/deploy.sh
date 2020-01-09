echo "depply 4g_online..."
sudo systemctl stop 4g_online.service
sudo cp ./4g_online.service /lib/systemd/system/4g_online.service
sudo chmod 644 /lib/systemd/system/4g_online.service
sudo systemctl daemon-reload
sudo systemctl start 4g_online.service
sudo systemctl enable 4g_online.service

echo "depply 4g_ppp_replace..."
sudo systemctl stop 4g_ppp_replace.service
sudo cp ./4g_ppp_replace.service /lib/systemd/system/4g_ppp_replace.service
sudo chmod 644 /lib/systemd/system/4g_ppp_replace.service
sudo systemctl daemon-reload
sudo systemctl start 4g_ppp_replace.service
sudo systemctl enable 4g_ppp_replace.service

echo "depply serial_port..."
sudo systemctl stop serial_port.service
sudo cp ./serial_port.service /lib/systemd/system/serial_port.service
sudo chmod 644 /lib/systemd/system/serial_port.service
sudo chmod +x /lib/systemd/system/serial_port.service
sudo systemctl daemon-reload
sudo systemctl start serial_port.service
sudo systemctl enable serial_port.service

echo "depply mqtt_service..."
sudo systemctl stop mqtt_service.service
sudo cp ./mqtt_service.service /lib/systemd/system/mqtt_service.service
sudo chmod 644 /lib/systemd/system/mqtt_service.service
sudo systemctl daemon-reload
sudo systemctl start mqtt_service.service
sudo systemctl enable mqtt_service.service

echo "depply rtk_base_correction..."
sudo systemctl stop rtk_base_correction.service
sudo cp ./rtk_base_correction.service /lib/systemd/system/rtk_base_correction.service
sudo chmod 644 /lib/systemd/system/rtk_base_correction.service
sudo systemctl daemon-reload
sudo systemctl start rtk_base_correction.service
sudo systemctl enable rtk_base_correction.service

