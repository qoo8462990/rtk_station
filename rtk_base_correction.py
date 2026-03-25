import paho.mqtt.client as mqtt
import time
import serial
import binascii
import crcmod
import uuid
import attr
import urllib.request
import sys
import pytz
import datetime
import os
import math
import socket
from multiprocessing import Process
import numpy as np
#import NPi.GPIO as GPIO
import yaml

def get_utc_time():
    return int(datetime.datetime.now(tz=pytz.utc).timestamp() * 10000)

def is_internet_on():
	try:
		urllib.request.urlopen("http://www.google.com")
		return True
	except:
		return False


###################################### mqtt service init #########################################################
def on_message(client, userdata, message):
    print("message topic: ", message.topic)
    if message.topic == 'Security/system_info/time':
        client.server_latency = get_utc_time()-int(message.payload)
        client.server_alive = True


def on_connect(client, userdata, message):
    print(datetime.utcnow().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3], " message topic: ", message.topic)
    if message.topic == 'Security/system_info/time':
        client.server_latency = get_utc_time()-int(message.payload)
        client.server_alive = True


while not is_internet_on():
	pass
print('pass internet check')

with open('./config.yaml', 'r') as file:
        data = yaml.safe_load(file)

mqtt_username = data['fc_info']['displayserial36']
pw = data['fc_info']['coreserial36']

broker_address = data['mqtt']['host']
port = data['mqtt']['port']
print('Connect as:', mqtt_username, pw, broker_address, port)

mqtt_client1 = mqtt.Client(mqtt_username+"_rtk_correction")
mqtt_client1.username_pw_set(username='rtk_base'+mqtt_username,password=pw)
mqtt_client1.tls_set("./crt.crt")
mqtt_client1.tls_insecure_set(True)

mqtt_client1.on_message = on_message
mqtt_client1.on_connect = on_connect
try:
    mqtt_client1.connect(broker_address, int(port), keepalive=5) #connect to broker
except:
    time.sleep(1)
    print('mqtt_rtkStation connection failed')
mqtt_client1.loop_start()

mqtt_client1.server_alive = True
mqtt_client1.server_latency = 0 
mqtt_client1.tic = 0
mqtt_client1.toc = 0 
	
mqtt_client1.tic = get_utc_time()
print('Starting rounting rtk correction -> server')
log_filename = f"rtk_rx_{datetime.datetime.now().strftime('%Y%m%d_%H%M%S')}.bin"
rx_buffer = bytearray()
num_of_bytes = 0
ser_correction = serial.Serial('/dev/ttyUSB0', 460800)
while True:
	# rx_byte = ser_correction.read()
	# ser_correction.write(rx_byte)
	for i in range(0, 512):
		rx_byte = ser_correction.read()
		rx_buffer += rx_byte
		num_of_bytes += len(rx_byte)
	if num_of_bytes >= 512 - 1 :
		print("Route RTCM to Server", binascii.hexlify(rx_buffer))
		# print("Route RTCM to Server")
		# ser_correction.write(rx_buffer)
		mqtt_client1.publish(topic="rtk/rtk_base"+mqtt_username+"/mqtt_server/correction", payload=rx_buffer, qos=0, retain=False)
		with open(log_filename, 'ab') as log_file:
			log_file.write(rx_buffer)
		rx_buffer = bytearray()
		num_of_bytes = 0

	# internet_lost_handle
	mqtt_client1.toc = get_utc_time()
	if (mqtt_client1.toc - mqtt_client1.tic) > 100000: 
		mqtt_client1.tic = get_utc_time()
		print('service check')
		if not mqtt_client1.server_alive:
			print('server_timout or dead or internet lost')
			# os.system('sudo systemctl restart rtk_base_correction.service')
			mqtt_client1.server_alive = False


rtk_correction_listener()



