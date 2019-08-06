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
import numpy as np

conf = configuration.avicon_computer()

broker_address = conf.broker_address
port = conf.port
device_name = conf.device_name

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

LINK_START_BYTE = b'\x77'
LINK_OPERATION_COMMAND = b'\xaa'
LINK_OPERATION_RESPONSE = b'\xab'
LINK_OPERATION_BROADCAST = b'\xac'
LINK_ID_APP = b'\xFF'
LINK_ID_HGPS = b'\x01'
LINK_ID_LANDING_PLATFORM = b'\x05'
LINK_ID_NONE = b'\x00'
crc32_func = crcmod.mkCrcFun(0x104c11db7, initCrc=0xFFFFFFFF, xorOut=0, rev=False)
verbose = True

def crc32_padding(data):

	if len(data)%4 == 0 :
		return data
	elif len(data)%4 == 1:
		return data+bytearray(b'\x00\x00\x00')
	elif len(data)%4 == 2:
		return data+bytearray(b'\x00\x00')
	elif len(data)%4 == 3:
		return data+bytearray(b'\x00')
	else:
		print("error!")
		return data



AVILON_GPS_MODULE_BYTE = 0x04
AVILON_MAG_BYTE = 0xA2
AVILON_GPS_BYTE = 0xA3
AVILON_MAG_LEN	= 6
AVILON_GPS_LEN	= 42

ser = serial.Serial('/dev/ttyS1', 57600)
AVILON_GPS_PARSE_STATE_IDLE = 0
AVILON_GPS_PARSE_STATE_GOT_GPS_MODULE = 1
AVILON_GPS_PARSE_STATE_GOT_GPS = 2
AVILON_GPS_PARSE_STATE_GOT_MAG = 3
AVILON_GPS_PARSE_STATE_GOT_PAYLOAD = 4
AVILON_GPS_PARSE_STATE_GOT_CK = 5

class UBX:
 	pass
        

ubx_pvt = UBX()
# ubx_pvt.fixtype = 0
# ubx_pvt.sv_num= 0
# ubx_pvt.long=0
# ubx_pvt.lat=0
# ubx_pvt.height=0
# ubx_pvt.hAcc=9999999
# ubx_pvt.vAcc=9999999
# ubx_pvt.vn=0
# ubx_pvt.ve=0
# ubx_pvt.vd=0
# ubx_pvt.sAcc=9999999
# ubx_pvt.hDOP=9999999
@attr.s
class GPS_Status_pkt(object):

	itow	=attr.ib(type=int, default=0) 
	lon		=attr.ib(type=int, default=0)
	lat		=attr.ib(type=int, default=0)
	hMSL	=attr.ib(type=int, default=0)
	hAcc	=attr.ib(type=int, default=0)
	velN	=attr.ib(type=int, default=0)
	velE	=attr.ib(type=int, default=0)
	velD	=attr.ib(type=int, default=0)
	pAcc	=attr.ib(type=int, default=99999)
	vAcc	=attr.ib(type=int, default=99999)
	numSV	=attr.ib(type=int, default=0)
	gpsFix	=attr.ib(type=int, default=0)
@attr.s
class MAG_Status_pkt(object):

	heading_no_cali = attr.ib(type=float, default=0.0) 
	x = attr.ib(type=int, default=0) 
	y = attr.ib(type=int, default=0)
	z = attr.ib(type=int, default=0)
@attr.s
class GPS_update_flag(object):

	avilon_gps	=attr.ib(type=int, default=0) 
	avilon_mag	=attr.ib(type=int, default=0)

	avilon_gps_prec	=attr.ib(type=int, default=0) 
	avilon_mag_prec	=attr.ib(type=int, default=0)

def heading_no_cali_sense():
	
	yaw= math.atan2(mag_status_pkt.y,mag_status_pkt.x)*57.32484076433121
	
	if yaw < 0.0:
		yaw += 360.0

	return yaw

mag_status_pkt = MAG_Status_pkt()
gps_status_pkt = GPS_Status_pkt()
gps_module_update_flag = GPS_update_flag()

def decode(b):
	if decode.parse_state == AVILON_GPS_PARSE_STATE_IDLE:
		if b == AVILON_GPS_MODULE_BYTE:
			decode.idx = 0
			decode.pkt_len = 0
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_GPS_MODULE
			decode.buffer= bytearray()
			decode.buffer.append(b)
			decode.idx = decode.idx + 1

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_GPS_MODULE:
		if b == AVILON_GPS_BYTE:
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_GPS
			decode.buffer.append(b)
			decode.idx = decode.idx +1
		elif b == AVILON_MAG_BYTE:
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_MAG
			decode.buffer.append(b)
			decode.idx = decode.idx +1
		else:
			decode.parse_state = AVILON_GPS_PARSE_STATE_IDLE

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_GPS:
		decode.pkt_len = AVILON_GPS_LEN;

		decode.buffer.append(b)
		decode.idx = decode.idx +1

		if decode.idx >= (decode.pkt_len + 4):
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_CK

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_MAG:
		decode.pkt_len = AVILON_MAG_LEN;

		decode.buffer.append(b)
		decode.idx = decode.idx +1

		if decode.idx >= (decode.pkt_len + 4):
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_CK

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_PAYLOAD:
		
		decode.parse_state = AVILON_GPS_PARSE_STATE_IDLE
		# print(decode.buffer[2])

		if decode.pkt_len == AVILON_GPS_LEN:
			# print(binascii.hexlify(decode.buffer[:]))
			# print("got gps")
			gps_module_update_flag.avilon_gps = 1
			gps_module_update_flag.avilon_gps_prec += 1


			gps_status_pkt.itow   = int.from_bytes(decode.buffer[2:2+4], byteorder='little', signed=False)
			gps_status_pkt.lon	  = int.from_bytes(decode.buffer[6:6+4], byteorder='little', signed=True)
			gps_status_pkt.lat	  = int.from_bytes(decode.buffer[10:10+4], byteorder='little', signed=True)
			gps_status_pkt.hMSL   = int.from_bytes(decode.buffer[14:14+4], byteorder='little', signed=True)
			gps_status_pkt.hAcc   = int.from_bytes(decode.buffer[18:18+4], byteorder='little', signed=False)
			gps_status_pkt.velN   = int.from_bytes(decode.buffer[22:22+4], byteorder='little', signed=True)
			gps_status_pkt.velE   = int.from_bytes(decode.buffer[26:26+4], byteorder='little', signed=True)
			gps_status_pkt.velD   = int.from_bytes(decode.buffer[30:30+4], byteorder='little', signed=True)
			gps_status_pkt.pAcc   = int.from_bytes(decode.buffer[34:34+4], byteorder='little', signed=False)
			gps_status_pkt.vAcc   = int.from_bytes(decode.buffer[38:38+4], byteorder='little', signed=False)
			gps_status_pkt.numSV  = int.from_bytes(decode.buffer[42:42+1], byteorder='little', signed=False)
			gps_status_pkt.gpsFix = int.from_bytes(decode.buffer[43:43+1], byteorder='little', signed=False)
 
			# UBXposLLH_itow 		= int.from_bytes(decode.buffer[2:2+4], byteorder='little', signed=False)
			# UBXposLLH_lon 		= int.from_bytes(decode.buffer[4+6:6+4], byteorder='little', signed=True)
			# UBXposLLH_lat 		= int.from_bytes(decode.buffer[8+6:10+4], byteorder='little', signed=True)
			# UBXposLLH_height 	=  int.from_bytes(decode.buffer[12+6:16+6], byteorder='little', signed=True)
			# UBXposLLH_hMSL 		=  int.from_bytes(decode.buffer[16+6:20+6], byteorder='little', signed=True)	
			# UBXposLLH_hAcc 		=  int.from_bytes(decode.buffer[20+6:24+6], byteorder='little', signed=False)	
			# UBXposLLH_VAcc 		=  int.from_bytes(decode.buffer[24+6:28+6], byteorder='little', signed=False)	
			return AVILON_GPS_BYTE

		if decode.pkt_len == AVILON_MAG_LEN:
			# print(binascii.hexlify(decode.buffer[:]))
			# print("got mag")
			gps_module_update_flag.avilon_mag = 1
			gps_module_update_flag.avilon_mag_prec += 1

			mag_status_pkt.x = int.from_bytes(decode.buffer[2:2+2], byteorder='little', signed=True)
			mag_status_pkt.y = int.from_bytes(decode.buffer[4:4+2], byteorder='little', signed=True)
			mag_status_pkt.z = int.from_bytes(decode.buffer[6:6+2], byteorder='little', signed=True)
			mag_status_pkt.heading_no_cali = heading_no_cali_sense()

			
			return AVILON_MAG_BYTE
		return 0

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_CK:
		CK_A = 0
		CK_B = 0
		for x in range(0, decode.pkt_len + 2):
			CK_A += decode.buffer[x]
			CK_B += CK_A
		CK_A = np.uint8(CK_A)
		CK_B = np.uint8(CK_B)
		
		# print(CK_A,",",decode.buffer[decode.pkt_len+2]) 
		# print(CK_B,",",decode.buffer[decode.pkt_len+3])
		
		if CK_A == decode.buffer[decode.pkt_len+2] and CK_B == decode.buffer[decode.pkt_len+3]:
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_PAYLOAD
		else:
			decode.parse_state = AVILON_GPS_PARSE_STATE_IDLE
  		
		pass 
	elif decode.parse_state == UBX_PARSE_STATE_GOT_CK_B:
		pass 
	return 0

decode.parse_state = AVILON_GPS_PARSE_STATE_IDLE
decode.buffer = []
decode.idx = 0
decode.pkt_len = 0


a = avilink.Monitor() 
packet = avilink.AviLinkPacket()




def on_message(client, userdata, message):
	
	# print("message topic: ", message.topic)
	if message.topic == 'Security/system_info/time':
		client.server_latency = get_utc_time()-int(message.payload)
		client.server_alive = True
		print('latency:',abs(client.server_latency))
	else:
		ser.write(message.payload)
    # print("message received: ", binascii.hexlify(message.payload))
	#print("message topic: ", message.topic)
	#print("message received: ", binascii.hexlify(message.payload))


mqtt_client1 = mqtt.Client(device_name)
mqtt_client1.username_pw_set(username=device_name,password=device_name)
mqtt_client1.tls_set('/home/avilon/landing_platform_nanopi/key/'+broker_address+'.crt')
mqtt_client1.on_message = on_message
mqtt_client1.connect(broker_address,port,keepalive=20)
mqtt_client1.subscribe("Security/system_info/time")
mqtt_client1.loop_start()
mqtt_client1.server_alive = True
mqtt_client1.server_latency = 0 
mqtt_client1.tic = 0
mqtt_client1.toc = 0 

print('Landing Platform Broadcast')

while True:

	rx_byte = int.from_bytes(ser.read(), byteorder='little', signed=False)
	# gps_module_update_flag.precalar += decode(rx_byte)
	# if gps_module_update_flag.precalar >= 30 and gps_module_update_flag.UBXposLLH_0x02 == 1 and gps_module_update_flag.UBXsol_0x06 == 1 and gps_module_update_flag.UBXvelned_0x12 ==1:
	ret = decode(rx_byte)
	if ret == AVILON_GPS_BYTE:
		if gps_module_update_flag.avilon_gps_prec >= 10:
			gps_module_update_flag.avilon_gps_prec = 0
			send_buff, length = a.pack_landing_platform_gps_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
									gps_status_pkt.itow,
									gps_status_pkt.lon,
									gps_status_pkt.lat,
									gps_status_pkt.hMSL,
									gps_status_pkt.hAcc,
									gps_status_pkt.velN,
									gps_status_pkt.velE,
									gps_status_pkt.velD,
									gps_status_pkt.pAcc,
									gps_status_pkt.vAcc,
									gps_status_pkt.numSV,
									gps_status_pkt.gpsFix)
			mqtt_client1.publish(topic="Security/"+conf.device_name+"/mqtt_server/avilink", payload=send_buff, qos=0, retain=False)
			print(gps_status_pkt)

			
	elif ret == AVILON_MAG_BYTE:

		if gps_module_update_flag.avilon_mag_prec >= 100:
			gps_module_update_flag.avilon_mag_prec = 0
			send_buff, length = a.pack_landing_platform_mag_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
				mag_status_pkt.heading_no_cali,
				mag_status_pkt.x,
				mag_status_pkt.y,
				mag_status_pkt.z)
			mqtt_client1.publish(topic="Security/"+conf.device_name+"/mqtt_server/avilink", payload=send_buff, qos=0, retain=False)

			print(mag_status_pkt)


	# internet_lost_handle
	mqtt_client1.toc = get_utc_time()
	if (mqtt_client1.toc - mqtt_client1.tic) > 50000: 
		# check internet or server every 5s
		# because ffmpeg reconnect time = 4s
		mqtt_client1.tic = get_utc_time()
		if not mqtt_client1.server_alive:
			print('server_timout or dead or internet lost')
			os.system('sudo systemctl restart landing_platform.service')
		mqtt_client1.server_alive = False
