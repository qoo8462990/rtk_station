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

GPIO_PIN_CM = 201
GPIO.setmode(GPIO.RAW)
GPIO.setup(GPIO_PIN_CM,GPIO.OUT)
GPIO.output(GPIO_PIN_CM,False)

GPIO_PIN_NET = 200
GPIO.setmode(GPIO.RAW)
GPIO.setup(GPIO_PIN_NET,GPIO.OUT)
GPIO.output(GPIO_PIN_NET,False)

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

###################################### enable serial port service #############################################################################

# start serial port service
# os.system('sudo systemctl restart serial_port.service')

###################################### create internal udp tcp client #############################################################################

# start internal commmunication service
if conf.is_unix_udp:
    #create mqtt avicon udp rx
    server_address = '/dev/shm/mqtt_server'
    # Make sure the socket does not already exist
    try:
        os.unlink(server_address)
    except OSError:
        if os.path.exists(server_address):
            raise
    
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    sock.bind(server_address)
    
    time.sleep(1)
    
    #create mqtt avicon tx to serial port
    udp_client1 = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    udp_client1_address = '/dev/shm/serial_server'
    try:
        udp_client1.connect(udp_client1_address)
    except socket.error as msg:
        print(msg)
        sys.exit(1)
    print('connecting to {}'.format(udp_client1_address))
else:
    #create internal internet udp socket
    serial_port_addr = 10000
    mqtt_avicon_addr = 10001
    avision_addr = 10002
    #CREATE MQTT AVICON SERVICE RX
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server_address = ('localhost', mqtt_avicon_addr)
    sock.bind(server_address)
    
    #CREATE MQTT AVICON TO SERIAL PORT TX
    udp_client1 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_client1_address = ('localhost', serial_port_addr)


###################################### mqtt routing code ####################################################
def listening_from_clients(client):
	print('hello')
	while True:	
		# landing platform code, no pkt control
		rx_byte, address = sock.recvfrom(1024)
		client.publish(topic="rtk/"+conf.device_name+"/mqtt_server/avilink", payload=rx_byte, qos=0, retain=False)
		print("From:", address, binascii.hexlify(rx_byte))

		GPIO.output(GPIO_PIN_CM,True)

		# internet_lost_handle
		client.toc = get_utc_time()
		if (client.toc - client.tic) > 200000: 
			GPIO.output(GPIO_PIN_CM,False)
		    # check internet or server every 20s
		    # because ffmpeg reconnect time = 4s
			client.tic = get_utc_time()
			if not mqtt_client1.server_alive:
				print('server_timout or dead or internet lost')
				os.system('sudo systemctl restart mqtt_service.service && sudo systemctl restart serial_port.service')
			client.server_alive = False


###################################### mqtt service init #########################################################
def on_message(client, userdata, message):
    print("message topic: ", message.topic)
    if message.topic == 'Security/system_info/time':
        client.server_latency = get_utc_time()-int(message.payload)
        client.server_alive = True

def on_subscribe(client, userdata, mid, granted_qos):
	os.system('sudo systemctl start rtk_base_correction.service')
	print("subcribe : ", client, userdata, mid, granted_qos)
	GPIO.output(GPIO_PIN_NET,True)


mqtt_client1 = mqtt.Client(device_name)
mqtt_client1.username_pw_set(username=device_name,password=device_name)
mqtt_client1.tls_set('/home/avilon/cm_nanopi/key/'+broker_address+'.crt')
mqtt_client1.on_message = on_message
mqtt_client1.on_subscribe = on_subscribe
mqtt_client1.connect(broker_address,port,keepalive=20)
mqtt_client1.subscribe("Security/system_info/time")
mqtt_client1.subscribe("rtk/mqtt_server/"+conf.device_name+"/avilink")
mqtt_client1.loop_start()
mqtt_client1.server_alive = True
mqtt_client1.server_latency = 0 
mqtt_client1.tic = 0
mqtt_client1.toc = 0 

mqtt_client1.num_of_bytes = 0
mqtt_client1.rx_buffer = bytearray()

mqtt_client1.tic = get_utc_time()
print('Starting rounting rtk infomation -> server')


listening_from_clients(mqtt_client1)
