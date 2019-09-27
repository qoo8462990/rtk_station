import paho.mqtt.client as mqtt
import time
import serial
import binascii
import crcmod
import uuid
import avilink
import attr
import urllib.request
import sys
import pytz
import datetime
import configuration
import os
import math
import socket
from multiprocessing import Process
import numpy as np

def get_utc_time():
    return int(datetime.datetime.now(tz=pytz.utc).timestamp() * 10000)

def is_internet_on():
	try:
		urllib.request.urlopen("http://www.google.com")
		return True
	except:
		return False

while not is_internet_on():
	pass
print('pass internet check')

conf = configuration.avicon_computer()

broker_address = conf.broker_address
port = conf.port
device_name = conf.device_name
print(conf.broker_address,conf.port, conf.device_name)

def rtk_correction_listener():

	mqtt_client1 = mqtt.Client(device_name+'_rtk_correction')
	mqtt_client1.username_pw_set(username=device_name,password=device_name)
	mqtt_client1.tls_set('/home/avilon/cm_nanopi/key/'+broker_address+'.crt')
	mqtt_client1.on_message = on_message
	mqtt_client1.connect(broker_address,port,keepalive=20)
	mqtt_client1.loop_start()
	mqtt_client1.server_alive = True
	mqtt_client1.server_latency = 0 
	mqtt_client1.tic = 0
	mqtt_client1.toc = 0 
	
	mqtt_client1.tic = get_utc_time()
	print('Starting rounting rtk correction -> server')

	rx_buffer = bytearray()
	num_of_bytes = 0
	ser_correction = serial.Serial('/dev/ttyS2', 38400)
	while True:
		# rx_byte = ser_correction.read()
		# ser_correction.write(rx_byte)

		for i in range(0, 100):
			rx_byte = ser_correction.read()
			rx_buffer += rx_byte
			num_of_bytes += len(rx_byte)

		if num_of_bytes >= 100 - 1:
			print(binascii.hexlify(rx_buffer))
			ser_correction.write(rx_buffer)
			mqtt_client1.publish(topic="Security/"+conf.device_name+"/mqtt_server/correction", payload=rx_buffer, qos=0, retain=False)
			rx_buffer = bytearray()
			num_of_bytes = 0

		# internet_lost_handle
		mqtt_client1.toc = get_utc_time()
		if (mqtt_client1.toc - mqtt_client1.tic) > 200000: 
			# print('mqtt service checking')
		    # check internet or server every 20s
		    # because ffmpeg reconnect time = 4s
			mqtt_client1.tic = get_utc_time()
			if not mqtt_client1.server_alive:
				print('server_timout or dead or internet lost')
				os.system('sudo systemctl restart rtk_base_correction.service')
			mqtt_client1.server_alive = False

###################################### mqtt service init #########################################################
def on_message(client, userdata, message):
    print("message topic: ", message.topic)
    if message.topic == 'Security/system_info/time':
        client.server_latency = get_utc_time()-int(message.payload)
        client.server_alive = True



rtk_correction_listener()