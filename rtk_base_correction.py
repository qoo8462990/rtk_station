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
import NPi.GPIO as GPIO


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

f=open('/dev/shm/configuration/configuration')
lines=f.readlines()
device_name = lines[0].split('\n')
broker_address = lines[1].split('\n')
device_password = lines[28].split('\n')
port = conf.port
print(broker_address[0],port, device_name[0], device_password[0])



def rtk_correction_listener():
	GPIO_PIN_RTK = 6
	 
	GPIO.setmode(GPIO.RAW)
	GPIO_PIN_RTK_state = False
	GPIO.setup(GPIO_PIN_RTK,GPIO.OUT)
	GPIO.output(GPIO_PIN_RTK,False)

	client = device_name[0]+'_rtk_correction'
	mqtt_client1 = mqtt.Client(client)
	mqtt_client1.username_pw_set(username=device_name[0],password=device_password[0])
	mqtt_client1.tls_set('/home/avilon/cm_nanopi/key/'+broker_address[0]+'.crt')
	mqtt_client1.on_message = on_message
	mqtt_client1.connect(broker_address[0],port,keepalive=20)
	mqtt_client1.subscribe("Security/system_info/time/#")
	mqtt_client1.loop_start()

	mqtt_client1.server_alive = True
	mqtt_client1.server_latency = 0 
	mqtt_client1.tic = 0
	mqtt_client1.toc = 0 
	
	mqtt_client1.tic = get_utc_time()
	print('Starting rounting rtk correction -> server')

	rx_buffer = bytearray()
	num_of_bytes = 0
	ser_correction = serial.Serial('/dev/ttyS1', 38400)
	while True:
		# rx_byte = ser_correction.read()
		# ser_correction.write(rx_byte)

		for i in range(0, 512):
			rx_byte = ser_correction.read()
			rx_buffer += rx_byte
			num_of_bytes += len(rx_byte)

		if num_of_bytes >= 512 - 1:
			# print(binascii.hexlify(rx_buffer))
			print("Route RTCM to Server")
			ser_correction.write(rx_buffer)
			mqtt_client1.publish(topic="rtk/"+device_name[0]+"/mqtt_server/correction", payload=rx_buffer, qos=0, retain=False)
			rx_buffer = bytearray()
			num_of_bytes = 0

			GPIO_PIN_RTK_state = not GPIO_PIN_RTK_state
			GPIO.output(GPIO_PIN_RTK,GPIO_PIN_RTK_state)
		
		# internet_lost_handle
		mqtt_client1.toc = get_utc_time()
		if (mqtt_client1.toc - mqtt_client1.tic) > 100000: 
			mqtt_client1.tic = get_utc_time()
			print('service check')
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
