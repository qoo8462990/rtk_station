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
import stat
import psutil
import NPi.GPIO as GPIO

verbosePKT = 0

conf = configuration.avicon_computer()
avi = avilink.Monitor() 
packet = avilink.AviLinkPacket()

GPIO_PIN_TIME = 203

GPIO.setmode(GPIO.RAW)
GPIO.setup(GPIO_PIN_TIME,GPIO.OUT)
GPIO.output(GPIO_PIN_TIME,False)

def rtk_correction_base_setting(rtk_base_info):
	print(rtk_base_info)

	os.system('sudo chmod u+x /dev/shm/configuration/configuration')

	# apply avilon rtk station
	if rtk_base_info[0] != 'NA': # avilon rtk base name
		replace_line('/dev/shm/configuration/configuration', 2, rtk_base_info[0]+"\n")
		# os.system('sudo systemctl stop ntrip_client.service')
		# os.system('sudo systemctl start rtk_rover_correction.service')
		# return
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	# apply ntrip
	if rtk_base_info[1] != 'NA': # ntrip username
		replace_line('/dev/shm/configuration/configuration', 3, rtk_base_info[1]+"\n")
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	if rtk_base_info[2] != 'NA': # ntrip username
		replace_line('/dev/shm/configuration/configuration', 4, rtk_base_info[2]+"\n")
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	if rtk_base_info[3] != 'NA': # ntrip username
		replace_line('/dev/shm/configuration/configuration', 5, rtk_base_info[3]+"\n")
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	if rtk_base_info[4] != 'NA': # ntrip username
		replace_line('/dev/shm/configuration/configuration', 6, rtk_base_info[4]+"\n")
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	if rtk_base_info[5] != 'NA': # ntrip username
		replace_line('/dev/shm/configuration/configuration', 7, rtk_base_info[5]+"\n")
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	if rtk_base_info[6] != 'NA': # ntrip username
		replace_line('/dev/shm/configuration/configuration', 8, rtk_base_info[6]+"\n")
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	if rtk_base_info[7] != 'NA': # ntrip username
		replace_line('/dev/shm/configuration/configuration', 9, rtk_base_info[7]+"\n")
	else:
		# os.system('sudo systemctl stop rtk_rover_correction.service')
		pass

	if int(rtk_base_info[8]) == 0:
		print(' disable all ')
		os.system('sudo systemctl stop rtk_base_correction.service')
		os.system('sudo systemctl stop ntrip_client.service')
	elif int(rtk_base_info[8]) == 1:
		print(' svin ')
		os.system('sudo systemctl stop ntrip_client.service')
		os.system('sudo systemctl start rtk_base_correction.service')
	elif int(rtk_base_info[8]) == 2:
		print(' fix point ')
		os.system('sudo systemctl stop ntrip_client.service')
		os.system('sudo systemctl start rtk_base_correction.service')
	elif int(rtk_base_info[8]) == 3:
		print(' ntrip converge ')
		os.system('sudo systemctl stop rtk_base_correction.service')
		os.system('sudo systemctl start ntrip_client.service')
	elif int(rtk_base_info[8]) == 4:
		print(' ntrip only ')
		os.system('sudo systemctl stop rtk_base_correction.service')
		os.system('sudo systemctl start ntrip_client.service')


def get_utc_time():
    return int(datetime.datetime.now(tz=pytz.utc).timestamp() * 10000)

def convertIpToInt(ip):
    return sum([int(ipField) << 8*index for index, ipField in enumerate(reversed(ip.split('.')))])
                      
def measure_temp():
    temp = os.popen('cat /sys/class/thermal/thermal_zone0/temp').readline()
    return temp
def replace_line(file_name, line_num, text):
    lines = open(file_name, 'r').readlines()
    lines[line_num] = text
    out = open(file_name, 'w+')
    out.writelines(lines)
    out.close()


###################################### create internal udp tcp client #############################################################################

# start internal commmunication service
if conf.is_unix_udp:
    # Create serial port rx
    server_address = '/dev/shm/serial_server'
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
    
    # serial port tx to mqtt avicon 
    client1 = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    client1_address = '/dev/shm/mqtt_server'
    try:
        client1.connect(client1_address)
    except socket.error as msg:
        print(msg)
        sys.exit(1)
    print('connecting to {}'.format(client1_address))
else:
    #create internal internet udp socket
    serial_port_addr = 10000
    mqtt_avicon_addr = 10001
    avision_addr = 10002
    #CREATE SERIAL PORT SERVICE RX
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    server_address = ('localhost', serial_port_addr)
    sock.bind(server_address)
    
    #CREATE SERIAL PORT TO MQTT AVICON TX
    client1 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client1_address = ('localhost', mqtt_avicon_addr)




############################################## AVILON UBX PROTOCOL DECODE###########################################################
AVILON_GPS_MODULE_BYTE = 0x04
AVILON_GPS_BYTE =  0xA3
AVILON_RTK_BYTE =  0xB3
AVILON_BATT_BYTE = 0xC3
AVILON_MAG_BYTE =  0xD3
AVILON_GPS_EXT_BYTE =  0xE3

AVILON_MAG_LEN	= 6
AVILON_GPS_LEN	= 42
AVILON_GPS_EXT_LEN = 41
AVILON_RTK_LEN	= 56
AVILON_BATT_LEN	= 12

AVILON_GPS_PARSE_STATE_IDLE = 0
AVILON_GPS_PARSE_STATE_GOT_GPS_MODULE = 1
AVILON_GPS_PARSE_STATE_GOT_GPS = 2
AVILON_GPS_PARSE_STATE_GOT_MAG = 3
AVILON_GPS_PARSE_STATE_GOT_RTK = 4
AVILON_GPS_PARSE_STATE_GOT_GPS_EXT = 5
AVILON_GPS_PARSE_STATE_GOT_BATT = 6
AVILON_GPS_PARSE_STATE_GOT_PAYLOAD = 7
AVILON_GPS_PARSE_STATE_GOT_CK = 8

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
class RTK_Status_pkt(object):
	itow = attr.ib(type=int, default=0) 
	gSpeed = attr.ib(type=int, default=0) 
	headMot = attr.ib(type=int, default=0) 
	sAcc = attr.ib(type=int, default=0) 
	headAcc = attr.ib(type=int, default=0) 
	dur = attr.ib(type=int, default=0) 
	obs = attr.ib(type=int, default=0) 
	meanAcc = attr.ib(type=int, default=0) 
	speed = attr.ib(type=int, default=0) 
	meanECEFX = attr.ib(type=int, default=0) 
	meanECEFY = attr.ib(type=int, default=0) 
	meanECEFZ = attr.ib(type=int, default=0) 
	meanXHP = attr.ib(type=int, default=0) 
	meanYHP = attr.ib(type=int, default=0) 
	meanZHP = attr.ib(type=int, default=0) 
	reserved10 = attr.ib(type=int, default=0)
	flags = attr.ib(type=int, default=0) 
	valid = attr.ib(type=int, default=0) 
	active = attr.ib(type=int, default=0) 
	survey_type = attr.ib(type=int, default=0) 


@attr.s
class BATT_Status_pkt(object):

	v_batt = attr.ib(type=int, default=0) 
	dummy1 = attr.ib(type=int, default=0)
	dummy2 = attr.ib(type=int, default=0)
	dummy3 = attr.ib(type=int, default=0)
	dummy4 = attr.ib(type=int, default=0)
	dummy5 = attr.ib(type=int, default=0)

@attr.s
class GPS_Extension_pkt(object):
	pDOP = attr.ib(type=int, default=0) 
	nano= attr.ib(type=int, default=0) 
	year= attr.ib(type=int, default=0) 
	month = attr.ib(type=int, default=0) 
	day = attr.ib(type=int, default=0) 
	hour = attr.ib(type=int, default=0) 
	min = attr.ib(type=int, default=0) 
	sec = attr.ib(type=int, default=0) 
	ecefX = attr.ib(type=int, default=0) 
	ecefY = attr.ib(type=int, default=0) 
	ecefZ = attr.ib(type=int, default=0) 
	height = attr.ib(type=int, default=0) 
	hAcc = attr.ib(type=int, default=0) 
	vAcc = attr.ib(type=int, default=0) 
	ecefXHp = attr.ib(type=int, default=0) 
	ecefXHp = attr.ib(type=int, default=0) 
	ecefZHp = attr.ib(type=int, default=0) 
	version = attr.ib(type=int, default=0) 


@attr.s
class GPS_update_flag(object):

	avilon_gps	=attr.ib(type=int, default=0) 
	avilon_gps_ext	=attr.ib(type=int, default=0) 
	avilon_mag	=attr.ib(type=int, default=0)
	avilon_rtk	=attr.ib(type=int, default=0) 
	avilon_batt	=attr.ib(type=int, default=0)

	avilon_gps_prec	=attr.ib(type=int, default=0) 
	avilon_gps_ext_prec	=attr.ib(type=int, default=0) 
	avilon_mag_prec	=attr.ib(type=int, default=0)
	avilon_rtk_prec	=attr.ib(type=int, default=0)
	avilon_batt_prec =attr.ib(type=int, default=0) 

def heading_no_cali_sense():
	
	yaw= math.atan2(mag_status_pkt.y,mag_status_pkt.x)*57.32484076433121
	
	if yaw < 0.0:
		yaw += 360.0

	return yaw

mag_status_pkt = MAG_Status_pkt()
gps_status_pkt = GPS_Status_pkt()
rtk_status_pkt = RTK_Status_pkt()
batt_status_pkt = BATT_Status_pkt()
gps_extension_pkt = GPS_Extension_pkt()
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
		elif b == AVILON_BATT_BYTE:
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_BATT
			decode.buffer.append(b)
			decode.idx = decode.idx +1
		elif b == AVILON_RTK_BYTE:
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_RTK
			decode.buffer.append(b)
			decode.idx = decode.idx +1
		elif b == AVILON_GPS_EXT_BYTE:
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_GPS_EXT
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

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_BATT:
		decode.pkt_len = AVILON_BATT_LEN;

		decode.buffer.append(b)
		decode.idx = decode.idx +1

		if decode.idx >= (decode.pkt_len + 4):
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_CK

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_RTK:
		decode.pkt_len = AVILON_RTK_LEN;

		decode.buffer.append(b)
		decode.idx = decode.idx +1

		if decode.idx >= (decode.pkt_len + 4):
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_CK

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_GPS_EXT:
		decode.pkt_len = AVILON_GPS_EXT_LEN;

		decode.buffer.append(b)
		decode.idx = decode.idx +1

		if decode.idx >= (decode.pkt_len + 4):
			decode.parse_state = AVILON_GPS_PARSE_STATE_GOT_CK

	elif decode.parse_state == AVILON_GPS_PARSE_STATE_GOT_PAYLOAD:
		
		decode.parse_state = AVILON_GPS_PARSE_STATE_IDLE
		# print(decode.buffer[2])

		if decode.pkt_len == AVILON_GPS_LEN:
			# print(binascii.hexlify(decode.buffer[:]))
			if verbosePKT:
				print("got gps")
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
 
			return AVILON_GPS_BYTE

		if decode.pkt_len == AVILON_MAG_LEN:
			# print(binascii.hexlify(decode.buffer[:]))
			if verbosePKT:
				print("got       mag")
			gps_module_update_flag.avilon_mag = 1
			gps_module_update_flag.avilon_mag_prec += 1

			mag_status_pkt.x = int.from_bytes(decode.buffer[2:2+2], byteorder='little', signed=True)
			mag_status_pkt.y = int.from_bytes(decode.buffer[4:4+2], byteorder='little', signed=True)
			mag_status_pkt.z = int.from_bytes(decode.buffer[6:6+2], byteorder='little', signed=True)
			mag_status_pkt.heading_no_cali = heading_no_cali_sense()

			
			return AVILON_MAG_BYTE

		if decode.pkt_len == AVILON_BATT_LEN:
			# print(binascii.hexlify(decode.buffer[:]))
			if verbosePKT:
				print("got               batt")
			gps_module_update_flag.avilon_batt = 1
			gps_module_update_flag.avilon_batt_prec += 1

			batt_status_pkt.v_batt = int.from_bytes(decode.buffer[2:2+2], byteorder='little', signed=False)
			batt_status_pkt.dummy1 = int.from_bytes(decode.buffer[4:4+2], byteorder='little', signed=False)
			batt_status_pkt.dummy2 = int.from_bytes(decode.buffer[6:6+2], byteorder='little', signed=False)
			batt_status_pkt.dummy3 = int.from_bytes(decode.buffer[8:8+2], byteorder='little', signed=False)
			batt_status_pkt.dummy4 = int.from_bytes(decode.buffer[10:10+2], byteorder='little', signed=False)
			batt_status_pkt.dummy5 = int.from_bytes(decode.buffer[12:12+2], byteorder='little', signed=False)
			
			return AVILON_BATT_BYTE

		if decode.pkt_len == AVILON_RTK_LEN:
			# print(binascii.hexlify(decode.buffer[:]))
			if verbosePKT:
				print("got                      rtk")
			gps_module_update_flag.avilon_rtk = 1
			gps_module_update_flag.avilon_rtk_prec += 1

			rtk_status_pkt.itow = int.from_bytes(decode.buffer[2:2+4], byteorder='little', signed=True)
			rtk_status_pkt.gSpeed = int.from_bytes(decode.buffer[6:6+4], byteorder='little', signed=False)
			rtk_status_pkt.headMot = int.from_bytes(decode.buffer[10:10+4], byteorder='little', signed=True)
			rtk_status_pkt.sAcc = int.from_bytes(decode.buffer[14:14+4], byteorder='little', signed=False)
			rtk_status_pkt.headAcc = int.from_bytes(decode.buffer[18:18+4], byteorder='little', signed=False)
			rtk_status_pkt.dur = int.from_bytes(decode.buffer[22:22+4], byteorder='little', signed=False)
			rtk_status_pkt.obs = int.from_bytes(decode.buffer[26:26+4], byteorder='little', signed=False)
			rtk_status_pkt.meanAcc = int.from_bytes(decode.buffer[30:30+4], byteorder='little', signed=False)
			rtk_status_pkt.speed = int.from_bytes(decode.buffer[34:34+4], byteorder='little', signed=True)
			rtk_status_pkt.meanECEFX = int.from_bytes(decode.buffer[38:38+4], byteorder='little', signed=True)
			rtk_status_pkt.meanECEFY = int.from_bytes(decode.buffer[42:42+4], byteorder='little', signed=True)
			rtk_status_pkt.meanECEFZ = int.from_bytes(decode.buffer[46:46+4], byteorder='little', signed=True)
			rtk_status_pkt.meanXHP = int.from_bytes(decode.buffer[50:50+1], byteorder='little', signed=True)
			rtk_status_pkt.meanYHP = int.from_bytes(decode.buffer[51:51+1], byteorder='little', signed=True)
			rtk_status_pkt.meanZHP = int.from_bytes(decode.buffer[52:52+1], byteorder='little', signed=True)
			rtk_status_pkt.reserved10 = int.from_bytes(decode.buffer[53:53+1], byteorder='little', signed=False)
			rtk_status_pkt.flags = int.from_bytes(decode.buffer[54:54+1], byteorder='little', signed=False)
			rtk_status_pkt.valid = int.from_bytes(decode.buffer[55:55+1], byteorder='little', signed=False)
			rtk_status_pkt.active = int.from_bytes(decode.buffer[56:56+1], byteorder='little', signed=False)
			rtk_status_pkt.survey_type = int.from_bytes(decode.buffer[57:57+1], byteorder='little', signed=False)

			return AVILON_RTK_BYTE

	

		if decode.pkt_len == AVILON_GPS_EXT_LEN:
			# print(binascii.hexlify(decode.buffer[:]))
			if verbosePKT:
				print("got                             gps ext")
			gps_module_update_flag.avilon_gps_ext= 1
			gps_module_update_flag.avilon_gps_ext_prec += 1

			gps_extension_pkt.pDOP = int.from_bytes(decode.buffer[2:2+2], byteorder='little', signed=False)
			gps_extension_pkt.nano = int.from_bytes(decode.buffer[4:4+4], byteorder='little', signed=True)
			gps_extension_pkt.year = int.from_bytes(decode.buffer[8:8+2], byteorder='little', signed=False)
			gps_extension_pkt.month = int.from_bytes(decode.buffer[10:10+1], byteorder='little', signed=False)
			gps_extension_pkt.day = int.from_bytes(decode.buffer[11:11+1], byteorder='little', signed=False)
			gps_extension_pkt.hour = int.from_bytes(decode.buffer[12:12+1], byteorder='little', signed=False)
			gps_extension_pkt.min = int.from_bytes(decode.buffer[13:13+1], byteorder='little', signed=False)
			gps_extension_pkt.sec = int.from_bytes(decode.buffer[14:14+1], byteorder='little', signed=False)

			gps_extension_pkt.ecefX = int.from_bytes(decode.buffer[15:15+4], byteorder='little', signed=True)
			gps_extension_pkt.ecefY = int.from_bytes(decode.buffer[19:19+4], byteorder='little', signed=True)
			gps_extension_pkt.ecefZ = int.from_bytes(decode.buffer[23:23+4], byteorder='little', signed=True)
			gps_extension_pkt.height = int.from_bytes(decode.buffer[27:27+4], byteorder='little', signed=True)
			gps_extension_pkt.hAcc = int.from_bytes(decode.buffer[31:31+4], byteorder='little', signed=False)
			gps_extension_pkt.vAcc = int.from_bytes(decode.buffer[35:35+4], byteorder='little', signed=False)
			gps_extension_pkt.ecefXHp = int.from_bytes(decode.buffer[39:39+1], byteorder='little', signed=True)
			gps_extension_pkt.ecefYHp = int.from_bytes(decode.buffer[40:40+1], byteorder='little', signed=True)
			gps_extension_pkt.ecefZHp = int.from_bytes(decode.buffer[41:41+1], byteorder='little', signed=True)
			gps_extension_pkt.version = int.from_bytes(decode.buffer[42:42+1], byteorder='little', signed=False)

			return AVILON_GPS_EXT_BYTE	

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



###################################### serial port init #############################################################################

# gps serial port
ser_gps = serial.Serial('/dev/ttyS2', 115200)


###################################### check internet provider #############################################################################

def read_4g_setting(ser_try_4G_port1):

	IMEI_TRY_TIME = 20
	CIMI_TRY_TIME = 5

	rx_buffer = bytearray()

	# set echo mode
	ser_try_4G_port1.flush()
	ser_try_4G_port1.write(bytes(b'ATE0\r'))
	while True:
		time.sleep(0.2)
		rx_buffer = ser_try_4G_port1.readline()
		at_command = str(rx_buffer, encoding = "utf-8")
		break

	ser_try_4G_port1.flush()
	ser_try_4G_port1.readline()
	
	# request IMEI
	try_times = 0
	print("gogogogo")
	ser_try_4G_port1.write(bytes(b'AT+CGSN\r'))
	while True:
		time.sleep(0.2)
		rx_buffer = ser_try_4G_port1.readline()
		at_command = str(rx_buffer, encoding = "utf-8")
		print("lala", try_times,at_command)

		at_command_info = at_command.split( )
		if try_times > IMEI_TRY_TIME:
			print("ME ERROR")
			ser_try_4G_port1.write(bytes(b'AT+QPOWD\r'))
			if conf.enable_4g:
				if conf.enable_4g_reconnect:
					os.system('sudo reboot')
				else:
					os.system('sudo systemctl restart mqtt_avicon.service')
					os.system('sudo systemctl stop serial_port.service')
					os.system('sudo chmod u+x /dev/shm/configuration/configuration')
					replace_line('/dev/shm/configuration/configuration', 34, "\n")
			break

		if len(at_command_info) == 1:
			if at_command_info[0] != 'OK':
				try:
					IMEI = int(at_command_info[0])
					print("IMEI:",IMEI)
					os.system('sudo chmod u+x /dev/shm/configuration/configuration')
					replace_line('/dev/shm/configuration/configuration', 34, str(IMEI)+"\n")
					break;
				except ValueError:
					pass
			else:
				ser_try_4G_port1.flush()
				try_times = try_times+1
		else:
			ser_try_4G_port1.flush()
			try_times = try_times+1
		pass

	try_times = 0
	ser_try_4G_port1.flush()

	# ser_try_4G_port1.write(bytes(b'AT+QCCID\r'))
	# request CIMI
	ser_try_4G_port1.write(bytes(b'AT+CIMI\r'))
	while True:
		time.sleep(0.2)
		rx_buffer = ser_try_4G_port1.readline()
		at_command = str(rx_buffer, encoding = "utf-8")

		print(try_times,at_command)
		at_command_info = at_command.split( )
		if try_times > CIMI_TRY_TIME:
			print("SIM ERROR")
			ser_try_4G_port1.write(bytes(b'AT+QPOWD\r'))
			if conf.enable_4g_reconnect:
				if conf.enable_4g:
					os.system('sudo reboot')
			else:
				os.system('sudo systemctl restart mqtt_avicon.service')
				os.system('sudo systemctl stop serial_port.service')
				os.system('sudo chmod u+x /dev/shm/configuration/configuration')
				replace_line('/dev/shm/configuration/configuration', 33, "\n")
			break

		if len(at_command_info) == 1:
			if at_command_info[0] != 'OK':
					try:
						CIMI = int(at_command_info[0])
						print("CIMI:",CIMI)
						os.system('sudo chmod u+x /dev/shm/configuration/configuration')
						replace_line('/dev/shm/configuration/configuration', 33, str(CIMI)+"\n")
						break;
					except ValueError:
						pass
			else:
					ser_try_4G_port1.flush()
					try_times = try_times+1
		else:
			ser_try_4G_port1.flush()
			try_times = try_times+1
		pass



def check_rdnis_available_sequence():

	is_usb_alive = os.path.exists('/dev/ttyACM0')

	if is_usb_alive == True: 

		ser_4g_at_cmd_port = serial.Serial(
						port='/dev/ttyACM0',
						baudrate=115200,
						parity=serial.PARITY_NONE,
						stopbits=serial.STOPBITS_ONE,
						bytesize=serial.EIGHTBITS,
						timeout=1)
	
		ser_4g_at_cmd_port.write(bytes(b'AT+CPIN?\r'))

	# check 4g is avaliable sequence
		rx_buffer = bytearray()
		while True: 
			ser_4g_at_cmd_port.write(bytes(b'AT+CPIN?\r'))
			rx_buffer = ser_4g_at_cmd_port.readline()
			at_command = str(rx_buffer, encoding = "utf-8")
			at_command_info = at_command.split( )
		
			if len(at_command_info) == 3: # CM ERROR MSG 
				if at_command_info[0] == '+CME' and at_command_info[1] == 'ERROR:':
					print('sim card error')
					# restart 4g device
					# ser_4g_at_cmd_port.write(bytes(b'AT+QPOWD\r'))
					ser_4g_at_cmd_port.close()
					return False
		
			if len(at_command_info) == 2: # cpin len
				if at_command_info[0] == '+CPIN:' and at_command_info[1] == 'READY':
					print('sim card is ready')
					read_4g_setting(ser_4g_at_cmd_port)
					return True
		# return True
	else:
		return False

def check_4g_available_sequence():
	ttydevice_name = []
	for i in range(10):
		check_usb_name = '/dev/ttyUSB'+str(i)
		is_usb_alive = os.path.exists(check_usb_name)
		if is_usb_alive == True: 
			ttydevice_name.append(check_usb_name)

	# usb can only install 4g dongle ############################
	if len(ttydevice_name) == 4:
		print("EC25: ", ttydevice_name)
	
		_4g_at_cmd_port = ttydevice_name[2]
		ser_4g_at_cmd_port = serial.Serial(
						port=_4g_at_cmd_port,
						baudrate=115200,
						parity=serial.PARITY_NONE,
						stopbits=serial.STOPBITS_ONE,
						bytesize=serial.EIGHTBITS,
						timeout=1)
	
		ser_4g_at_cmd_port.write(bytes(b'AT+CPIN?\r'))
	else:
		print("EC25: 4G EC not detected")
		return False

	# check 4g is avaliable sequence
	rx_buffer = bytearray()
	while True: 
		ser_4g_at_cmd_port.write(bytes(b'AT+CPIN?\r'))
		rx_buffer = ser_4g_at_cmd_port.readline()
		at_command = str(rx_buffer, encoding = "utf-8")
		at_command_info = at_command.split( )
	
		if len(at_command_info) == 3: # CM ERROR MSG 
			if at_command_info[0] == '+CME' and at_command_info[1] == 'ERROR:':
				print('sim card error')
				# restart 4g device
				ser_4g_at_cmd_port.write(bytes(b'AT+QPOWD\r'))
				ser_4g_at_cmd_port.close()
				return False
	
		if len(at_command_info) == 2: # cpin len
			if at_command_info[0] == '+CPIN:' and at_command_info[1] == 'READY':
				print('sim card is ready')
				read_4g_setting(ser_4g_at_cmd_port)
				return True

def check_ethernet_available_sequence():


	ttydevice_name = []
	for i in range(10):
		check_usb_name = '/dev/ttyUSB'+str(i)
		is_usb_alive = os.path.exists(check_usb_name)
		if is_usb_alive == True: 
			ttydevice_name.append(check_usb_name)
	
	
	# usb can only install 4g dongle ############################
	if len(ttydevice_name) == 4:
		print(ttydevice_name)
	
		_4g_at_cmd_port = ttydevice_name[2]
		ser_4g_at_cmd_port = serial.Serial(
						port=_4g_at_cmd_port,
						baudrate=115200,
						parity=serial.PARITY_NONE,
						stopbits=serial.STOPBITS_ONE,
						bytesize=serial.EIGHTBITS,
						timeout=1)
	read_4g_setting(ser_4g_at_cmd_port)
	try:
		ip_ethernet = os.popen('ip addr show eth0').read().split("inet")[1].split("/")[0]
		print(ip_ethernet)
		return True
	except Exception as e:
		return False



def check_wifi_available_sequence():
	addrs = psutil.net_if_addrs()
	if_addrs = sorted(addrs.keys())
	wireless_interface ='N/A'
	for addr in if_addrs:
	    if addr[0:2] == 'wl':
	        wireless_interface = addr
	        # enhace wifi power
	        os.system('iwconfig '+wireless_interface+' txpower 30')
	        print('wireless interface address: ',addr)
	        break
	try:
		ip_wireless = os.popen('ip addr show '+wireless_interface).read().split("inet")[1].split("/")[0]
		print(ip_wireless)
		return True
	except Exception as e:
		return False


###################################### check internet provider #############################################################################
# if check_ethernet_available_sequence() == True:
# 	print('using ethernet')
# 	conf.enable_4g = 2
# 	# os.system('sudo systemctl stop 4g_online.service')
# el
if check_wifi_available_sequence() == True:
	print('using wifi')
	conf.enable_4g = 0
	# os.system('sudo systemctl stop 4g_online.service')
elif check_4g_available_sequence() == True:
	print('using 4g')
	conf.enable_4g = 1
	# os.system('sudo systemctl restart 4g_online.service')
	# os.system('sudo systemctl restart 4g_ppp_replace.service')

	ttydevice_name = []
	for i in range(10):
		check_usb_name = '/dev/ttyUSB'+str(i)
		is_usb_alive = os.path.exists(check_usb_name)
		if is_usb_alive == True: 
			ttydevice_name.append(check_usb_name)

	ser_4g_at_cmd_port = serial.Serial(
					port=ttydevice_name[2],
					baudrate=115200,
					parity=serial.PARITY_NONE,
					stopbits=serial.STOPBITS_ONE,
					bytesize=serial.EIGHTBITS,
					timeout=1)

elif check_rdnis_available_sequence() == True:
	print('using RDNIS')
	conf.enable_4g = 3

	ser_4g_at_cmd_port = serial.Serial(
					port='/dev/ttyACM0',
					baudrate=115200,
					parity=serial.PARITY_NONE,
					stopbits=serial.STOPBITS_ONE,
					bytesize=serial.EIGHTBITS,
					timeout=1)

else:
	print('no internet avaliable')
	os.system('sudo systemctl restart serial_port.service')
	exit()

################################################################################################################################################################################################
print('************************** Start Landing Platform Broadcast **************************')

def gps_rtk_listener():

	while True:
	
		rx_gps_byte = int.from_bytes(ser_gps.read(), byteorder='little', signed=False)

		# print(rx_gps_byte)
		# for b in rx_gps_byte:
		if avi.decode(packet,rx_gps_byte) == True:
			# print("print payload:", packet.payload)
			if packet.op == avilink.AVILINK_OPERATION_COMMAND:
				if packet.id == avilink.AVILINK_SET_RTK_CORRECTION_BASE_ID:
					rtk_base_info = packet.payload.decode("utf-8") .split(",")
					rtk_correction_base_setting(rtk_base_info)
					# send_buff, length = avi.pack_set_rtk_correction_base_pkt(avilink.AVILINK_COMPONENT_ID_AVICON_COMPUTER,1)
					# client.rx_buffer += send_buff
					# client.num_of_bytes += length

				# gps_module_update_flag.precalar += decode(rx_byte)
		# if gps_module_update_flag.precalar >= 30 and gps_module_update_flag.UBXposLLH_0x02 == 1 and gps_module_update_flag.UBXsol_0x06 == 1 and gps_module_update_flag.UBXvelned_0x12 ==1:
		ret = decode(rx_gps_byte)
		if ret == AVILON_GPS_BYTE:
			if gps_module_update_flag.avilon_gps_prec >= 1:
				gps_module_update_flag.avilon_gps_prec = 0
				send_buff, length = avi.pack_gps_raw_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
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

				if gps_status_pkt.gpsFix == 5: # time mode
					GPIO.output(GPIO_PIN_TIME,True)
				else:
					GPIO.output(GPIO_PIN_TIME,False)

				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)
	
				# print(gps_status_pkt)
	
		elif ret == AVILON_MAG_BYTE:
	
			if gps_module_update_flag.avilon_mag_prec >= 1:
				gps_module_update_flag.avilon_mag_prec = 0
				send_buff, length = avi.pack_mag_raw_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
					mag_status_pkt.heading_no_cali,
					mag_status_pkt.x,
					mag_status_pkt.y,
					mag_status_pkt.z)
	
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)
	
				# print(mag_status_pkt)

		elif ret == AVILON_BATT_BYTE:
		
			if gps_module_update_flag.avilon_batt_prec >= 1:
				gps_module_update_flag.avilon_batt_prec = 0

				send_buff, length = avi.pack_battery_status_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
										batt_status_pkt.v_batt,
										batt_status_pkt.dummy1,
										batt_status_pkt.dummy2,
										batt_status_pkt.dummy3)
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)
				
				# print(batt_status_pkt)

		elif ret == AVILON_RTK_BYTE:
		
			if gps_module_update_flag.avilon_rtk_prec >= 1:
				gps_module_update_flag.avilon_rtk_prec = 0

				send_buff, length = avi.pack_rtk_ext_info_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
															  rtk_status_pkt.itow,
															  rtk_status_pkt.gSpeed,
															  rtk_status_pkt.headMot,
															  rtk_status_pkt.sAcc,
															  rtk_status_pkt.headAcc,
															  rtk_status_pkt.dur,
															  rtk_status_pkt.obs,
															  rtk_status_pkt.meanAcc,
															  rtk_status_pkt.speed,
															  rtk_status_pkt.meanECEFX,
															  rtk_status_pkt.meanECEFY,
															  rtk_status_pkt.meanECEFZ,
															  rtk_status_pkt.meanXHP,
															  rtk_status_pkt.meanYHP,
															  rtk_status_pkt.meanZHP,
															  rtk_status_pkt.reserved10,
															  rtk_status_pkt.flags,
															  rtk_status_pkt.valid,
															  rtk_status_pkt.active,
															  rtk_status_pkt.survey_type)
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)

				# print(rtk_status_pkt)

		elif ret == AVILON_GPS_EXT_BYTE:
			if gps_module_update_flag.avilon_gps_ext_prec >= 1:
				gps_module_update_flag.avilon_gps_ext_prec = 0
				# print(gps_extension_pkt)

		
def process_ethernet_sending():
	tic = 0
	toc = 0

	f=open('/dev/shm/configuration/configuration')
	lines=f.readlines()
	core_id_36 = lines[28].split('\n')
	display_id_36 = lines[30].split('\n')
	firmware_ver_str = lines[31].split('\n')
	boot_ver_str = lines[32].split('\n')
	CIMI = lines[33].split('\n')
	IMEI = lines[34].split('\n')

	try:
		ip_ethernet = os.popen('ip addr show eth0').read().split("inet")[1].split("/")[0]
		ip = convertIpToInt(ip_ethernet)
		print(ip_ethernet,ip)
	except Exception as e:
		ip = 0

	while True:
		# internet_lost_handle
		toc = get_utc_time()
		if (toc - tic) > 10000: 

			# print("temperature: ", int(measure_temp())/1000.0)
			temperature = int(measure_temp())/10.0
			send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
                                                            ip,
                                                            conf.enable_4g,
			                                                0,
			                                                0,
                                                			int(temperature))
			ser_gps.write(send_buff)
			if conf.is_unix_udp:
				client1.sendall(send_buff)
			else:
				client1.sendto(send_buff, client1_address)

			send_buff, length = avi.pack_computer_module_status_pkt(avilink.AVILINK_COMPONENT_ID_AVICON_COMPUTER,
								conf.version,
								conf.device_name,
								IMEI[0],
								CIMI[0],
								str(temperature),
								firmware_ver_str[0],
								boot_ver_str[0],
								core_id_36[0],
								display_id_36[0])		
			# print(binascii.hexlify(send_buff))
			# print(CIMI,IMEI)
			if length < 256:
				ser_gps.write(send_buff)
	
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)
			
			tic = get_utc_time()

def process_wifi_sending():
	tic = 0
	toc = 0

	# check wireless interface address
	addrs = psutil.net_if_addrs()
	if_addrs = sorted(addrs.keys())

	wireless_interface ='N/A'
	for addr in if_addrs:
		if addr[0:2] == 'wl':
			wireless_interface = addr
			# enhace wifi power
			os.system('iwconfig '+wireless_interface+' txpower 30')
			print('wireless interface address: ',addr)
			break

	tic = 0
	toc = 0
	while True:
		# internet_lost_handle
		toc = get_utc_time()
		if (toc - tic) > 10000: 
			try:
				#this code only for asus wifi dongle
				ip = os.popen('ip addr show '+wireless_interface).read().split("inet")[1].split("/")[0]
				cmd = "iwconfig "+wireless_interface+" | grep Signal | /usr/bin/awk '{print $4}' | /usr/bin/cut -d'=' -f2"
				strDbm = os.popen(cmd).read()
				if (strDbm):
					try: 
						dbm = int(os.popen(cmd).read())
						quality = 2 * (dbm + 100)
					except ValueError:
						signal = strDbm.split('/')
						dbm=int((int(signal[0])/2)-100)
						quality = 2 * (dbm + 100)
						
					# print (wireless_interface,ip,dbm,quality)
					# print("temperature: ", int(measure_temp())/1000.0)
					temperature = int(measure_temp())/10.0
					send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
													convertIpToInt(ip),
													conf.enable_4g,
													abs(dbm),
			                                        0,
                                                	int(temperature))
					# route internet status to flight control
					ser_gps.write(send_buff)

					# if conf.is_unix_udp:
					#     client1.sendall(send_buff)
					# else:
					#     client1.sendto(send_buff, client1_address)
				else:
					print ('Not in range or no Wi-Fi signal.')
			except OSError:
				print ('Not in range or no Wi-Fi signal.')
			
			tic = get_utc_time()

def process_4g_send_at():
	tic = 0
	toc = 0
	enable_4g_send_at = True

	while True:
		# internet_lost_handle
		toc = get_utc_time()
		if (toc - tic) > 10000: 

			if enable_4g_send_at:
				try:
					ser_4g_at_cmd_port.write(bytes(b'AT+CSQ\r'))
				except serial.SerialException:
					enable_4g_send_at = False
	
				try:
					print('AT send AT+CPIN?')
					ser_4g_at_cmd_port.write(bytes(b'AT+CPIN?\r'))
				except serial.SerialException:
					enable_4g_send_at = False
	
			
			tic = get_utc_time()


def process_4g_receive():


	f=open('/dev/shm/configuration/configuration')
	lines=f.readlines()
	core_id_36 = lines[28].split('\n')
	display_id_36 = lines[30].split('\n')
	firmware_ver_str = lines[31].split('\n')
	boot_ver_str = lines[32].split('\n')
	CIMI = lines[33].split('\n')
	IMEI = lines[34].split('\n')

	rx_buffer = bytearray()
	while True: 

		rx_buffer = ser_4g_at_cmd_port.readline()
		at_command = str(rx_buffer, encoding = "utf-8")
		at_command_info = at_command.split( )
		print(at_command)


		if len(at_command_info) == 2: # csq len
			if at_command_info[0] == '+CSQ:':
				csq_value = at_command_info[1].split(",")
				# print('4G port1: ' + at_command_info[0],csq_value[0],csq_value[1])
				
				print("temperature: ", int(measure_temp())/1000.0)
				temperature = int(measure_temp())/10.0
				send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
															0,
															conf.enable_4g,
															int(csq_value[0]),
															int(csq_value[1]),
															int(temperature))
				ser_gps.write(send_buff)
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)


				send_buff, length = avi.pack_computer_module_status_pkt(avilink.AVILINK_COMPONENT_ID_AVICON_COMPUTER,
							conf.version,
							conf.device_name,
							IMEI[0],
							CIMI[0],
							temperature/100.0,
							firmware_ver_str[0],
							boot_ver_str[0],
							core_id_36[0],
							display_id_36[0])
				# print(binascii.hexlify(send_buff))
				# print(CIMI,IMEI)
				if length < 256:
					ser_gps.write(send_buff)
				
					if conf.is_unix_udp:
						client1.sendall(send_buff)
					else:
						client1.sendto(send_buff, client1_address)
				# mqtt_client1.publish(topic="Security/"+conf.device_name+"/mqtt_server/avilink", payload=send_buff, qos=2, retain=False)         
		
		if len(at_command_info) == 3: # CM ERROR MSG 
			if at_command_info[0] == '+CME' and at_command_info[1] == 'ERROR:':
				print('sim card error')
				# os.system('sudo systemctl stop serial_port.service')
				# ser_4g_at_cmd_port.write(bytes(b'AT+CFUN=1\r'))
				# if conf.enable_4g_reconnect:
				# 	os.system('sudo reboot')
				# else:
				# 	os.system('sudo systemctl restart deploy.service')
				# ser_4g_at_cmd_port.close()
		rx_buffer = bytearray()




if __name__ == '__main__':

	p1 = Process(target=gps_rtk_listener).start()

	if conf.enable_4g == 0:
		print('connecting using wifi')
		p2 = Process(target=process_wifi_sending).start()
	elif conf.enable_4g == 1:
		print('connecting using lte')
		p3 = Process(target=process_4g_send_at).start()
		p4 = Process(target=process_4g_receive).start()
	elif conf.enable_4g == 2:
		print('connecting using ethernet')
		p5 = Process(target=process_ethernet_sending).start()
	elif conf.enable_4g == 3:
		print('connecting using lte')
		p3 = Process(target=process_4g_send_at).start()
		p4 = Process(target=process_4g_receive).start()
