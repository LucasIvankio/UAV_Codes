set +x

pushd /usr/local/networking

sudo systemctl enable NetworkManager
sudo systemctl start NetworkManager

sudo systemctl stop dnsmasq
sudo systemctl stop hostapd
sudo systemctl disable hostapd

#Setup Access Point
sudo rm /etc/hostapd/hostapd.conf > /dev/null
sudo rm /etc/default/hostapd > /dev/null

# Copy in dhcp settings useful for WPA Supplicant
sudo cp dhcpcd.config.wpa_supplicant /etc/dhcpcd.conf > /dev/null

sudo systemctl start dnsmasq
sudo systemctl start wpa_supplicant
sudo systemctl enable wpa_supplicant

sudo ip addr flush dev wlan0
sudo systemctl daemon-reload
sudo systemctl restart dhcpcd

sudo systemctl restart NetworkManager

echo -e "\nWifi Client state configured"

popd > /dev/null