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
from numpy import base_repr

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

# while not is_internet_on():
# 	pass
print('pass internet check')

def base36encode(number, alphabet='0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ'):
    """Converts an integer to a base36 string."""
    if not isinstance(number, (int)):
        raise TypeError('number must be an integer')

    base36 = ''
    sign = ''

    if number < 0:
        sign = '-'
        number = -number

    if 0 <= number < len(alphabet):
        return sign + alphabet[number]

    while number != 0:
        number, i = divmod(number, len(alphabet))
        base36 = alphabet[i] + base36

    return sign + base36

def base36decode(number):
    return int(number, 36)

def replace_line(file_name, line_num, text):
    lines = open(file_name, 'r').readlines()
    lines[line_num] = text
    out = open(file_name, 'w+')
    out.writelines(lines)
    out.close()

conf = configuration.avicon_computer()
packet = avilink.AviLinkPacket()
avi = avilink.Monitor()

broker_address = conf.broker_address
port = conf.port

# os.system('sudo systemctl restart rtk_base_correction.service')
os.system('sudo systemctl stop serial_port.service')
time.sleep(5)

with serial.Serial('/dev/ttyS2', 115200) as ser:

    start_time = 0
    got_fc_ver_resp = False
    _payload,length = avi.pack_cmd_request_fc_ver_and_id(avilink.AVILINK_COMPONENT_ID_APP, 1 )
    # print(_payload)
    ser.write(_payload)
    while not got_fc_ver_resp :

        if (time.time() - start_time ) > 2:
            start_time = time.time()
            ser.write(_payload)
            print(time.time(),"resending...")

        bs = ser.read(ser.in_waiting)
        for b in bs:
            if avi.decode(packet, b) == True:
                # print("got it",packet)
                if packet.op == avilink.AVILINK_OPERATION_RESPONSE:
                    
                    if packet.id == avilink.AVILINK_CMD_REQUEST_FC_VER_AND_ID:
                        print("got fc version")
                        firmware_ver = []
                        core_id = []
                        display_id = []
                        ack,firmware_ver,boot_ver,core_id,display_id= avi.decode_resp_request_fc_ver_and_id(packet) 
                        print("ack:", ack)
                        print("firmware_ver:",firmware_ver )
                        print("boot ver:",boot_ver)
                        print("core_id:", binascii.hexlify(core_id) )
                        print("display_id:",binascii.hexlify(display_id) )
                        
                        firmware_ver_str  = firmware_ver.decode('utf-8')
                        boot_ver_str  = boot_ver.decode('utf-8')

                        print("firmware_ver:",firmware_ver_str )
                        print("boot ver:",boot_ver_str)
                        
                        display_id_int  = int.from_bytes( display_id, byteorder='little', signed=False )
                        core_id_int  = int.from_bytes( core_id, byteorder='little', signed=False )
                        print("order is LSB")
                        print("core id(hex):", hex(core_id_int),"len:",len(core_id))
                        print("core id(base10):", core_id_int)
                        print("core id(base36):", base36encode(core_id_int))
                        print("core id(base36 numpy)", base_repr(core_id_int, 36))
                        print("display id(hex):", hex(display_id_int),"len:",len(display_id))
                        print("display id(base10):", display_id_int)
                        print("display id(base36):", base36encode(display_id_int))
                        print("display id(numpy base36):", base_repr(display_id_int, 36))

                        ser.close()
                        got_fc_ver_resp = True


###################################### enable serial port service #############################################################################

# start serial port service
os.system('sudo systemctl restart serial_port.service')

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
		client.publish(topic="rtk/"+mqtt_username+"/mqtt_server/avilink", payload=rx_byte, qos=0, retain=False)
		# print("From:", address, binascii.hexlify(rx_byte))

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

os.system('sudo chmod u+x /dev/shm/configuration/configuration')
# base10 core id
replace_line('/dev/shm/configuration/configuration', 27, str(core_id_int)+"\n")
# base36 core id
replace_line('/dev/shm/configuration/configuration', 28, base36encode(core_id_int)+"\n")
# base10 display id
replace_line('/dev/shm/configuration/configuration', 29, str(display_id_int)+"\n")
# base36 display id
replace_line('/dev/shm/configuration/configuration', 30, base36encode(display_id_int)+"\n")
replace_line('/dev/shm/configuration/configuration', 31, firmware_ver_str+"\n")
replace_line('/dev/shm/configuration/configuration', 32, boot_ver_str+"\n")

###################################### mqtt service init #########################################################
def on_message(client, userdata, message):
    print("message topic: ", message.topic)
    if message.topic == 'Security/system_info/time':
        client.server_latency = get_utc_time()-int(message.payload)
        client.server_alive = True

def on_subscribe(client, userdata, mid, granted_qos):
	# os.system('sudo systemctl start rtk_base_correction.service')
	print("subcribe : ", client, userdata, mid, granted_qos)
	GPIO.output(GPIO_PIN_NET,True)


mqtt_username = 'rtk_base'+base36encode(display_id_int)
replace_line('/dev/shm/configuration/configuration', 0, mqtt_username+"\n")

# start mqtt service
mqtt_client1 = mqtt.Client(mqtt_username)
mqtt_client1.username_pw_set(username=mqtt_username,password=base36encode(core_id_int))
# mqtt_client1.tls_set('/home/avilon/cm_nanopi/key/'+broker_address+'.crt')
mqtt_client1.tls_set("/usr/lib/ssl/certs/ca-certificates.crt")
mqtt_client1.on_message = on_message
mqtt_client1.on_subscribe = on_subscribe
try:
    mqtt_client1.connect(broker_address,port,keepalive=60)
except:
    time.sleep(1)
    print('connection failed')
    os.system('sudo systemctl restart mqtt_service.service')

mqtt_client1.subscribe("Security/system_info/time/#")
mqtt_client1.subscribe("rtk/mqtt_server/"+mqtt_username+"/avilink/#")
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
