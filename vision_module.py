import paho.mqtt.client as mqtt
import time
import serial
import binascii
import urllib.request
import uuid
# client1.publish("Topic's name", "Hello Ming")
def is_internet_on():
	try:
		urllib.request.urlopen("http://www.google.com")
		return True
	except:
		return False


while not is_internet_on():
	pass




num_of_bytes = 0
rx_buffer = bytearray()
ser = serial.Serial('/dev/odroid_serial', 115200, timeout = 1)
broker_address = "139.162.123.182"
mac_string = hex(uuid.getnode())
client1 = mqtt.Client("vision_module"+mac_string)
client1.username_pw_set(username="avilon_server",password="avilon20180609")
client1.connect(broker_address)
client1.loop_start()


while True:
	
	for i in range(0, 200): 
		rx_byte = int.from_bytes(ser.read(), byteorder='little', signed=False)
		rx_buffer.append(rx_byte);
		num_of_bytes += 1
	


	if num_of_bytes >= 200 - 1:
		print("publish :",binascii.hexlify(rx_buffer))
		client1.publish(topic="avicon/debug", payload=rx_buffer)
		client1.publish(topic="avicon/fcu_to_gcs", payload=rx_buffer)
		rx_buffer= bytearray()
		num_of_bytes = 0
	
	

client1.loop_stop()
ser.close()
