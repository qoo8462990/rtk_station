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
echo "depply landing_platform..."
sudo systemctl stop landing_platform.service
sudo cp ./landing_platform.service /lib/systemd/system/landing_platform.service
sudo chmod 644 /lib/systemd/system/landing_platform.service
sudo systemctl daemon-reload
sudo systemctl start landing_platform.service
sudo systemctl enable landing_platform.service