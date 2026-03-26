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
import os
import math
import socket
from multiprocessing import Process
from threading import Thread
from queue import Queue, Empty
import numpy as np
import stat
import psutil
import yaml
import base64

# export PYTHONIOENCODING=utf-8

verbosePKT = 0

avi = avilink.Monitor() 
packet = avilink.AviLinkPacket()


def get_utc_time():
    return int(datetime.datetime.now(tz=pytz.utc).timestamp() * 10000)

def convertIpToInt(ip):
    return sum([int(ipField) << 8*index for index, ipField in enumerate(reversed(ip.split('.')))])


def landing_platform_publisher(client, gps_info):

    output_payload = bytearray()
    send_buff, length = avi.pack_landing_platform_gps_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
                                        gps_status_pkt.itow,  #  itow
                                        gps_status_pkt.lon,     #  lon 
                                        gps_status_pkt.lat,     #  lat 
                                        gps_status_pkt.hMSL,  # hMSL
                                        gps_status_pkt.hAcc,  # hAcc
                                        gps_status_pkt.velN,  # velN
                                        gps_status_pkt.velE,  # velE
                                        gps_status_pkt.velD,  # velD
                                        gps_status_pkt.pAcc,  # pAcc
                                        gps_status_pkt.vAcc,  # vAcc
                                        gps_status_pkt.numSV,  # numSV
                                        gps_status_pkt.gpsFix)  # gpsFix
    output_payload = output_payload + send_buff
    
    send_buff, length = avi.pack_battery_status_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
										2520,
										0,
										0,
										0)
    output_payload = output_payload + send_buff

    send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
                                                            0,
                                                            1,
                                                            30,
                                                            0,
                                                            0)
    output_payload = output_payload + send_buff
    client.publish(topic="Security/"+'landing_platform'+mqtt_username+"/mqtt_server/avilink/data/telemetry", payload=output_payload, qos=0, retain=False)
                      

def rtk_base_publisher(client, gps_info):

    output_payload = bytearray()
    send_buff, length = avi.pack_landing_platform_gps_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
                                        gps_status_pkt.itow,  #  itow
                                        gps_status_pkt.lon,     #  lon 
                                        gps_status_pkt.lat,     #  lat 
                                        gps_status_pkt.hMSL,  # hMSL
                                        gps_status_pkt.hAcc,  # hAcc
                                        gps_status_pkt.velN,  # velN
                                        gps_status_pkt.velE,  # velE
                                        gps_status_pkt.velD,  # velD
                                        gps_status_pkt.pAcc,  # pAcc
                                        gps_status_pkt.vAcc,  # vAcc
                                        gps_status_pkt.numSV,  # numSV
                                        gps_status_pkt.gpsFix)  # gpsFix
    output_payload = output_payload + send_buff
    
    send_buff, length = avi.pack_battery_status_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
										2520,
										0,
										0,
										0)
    output_payload = output_payload + send_buff

    send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
                                                            0,
                                                            1,
                                                            30,
                                                            0,
                                                            0)
    output_payload = output_payload + send_buff
    # client.publish(topic="Security/"+'landing_platform'+mqtt_username+"/mqtt_server/avilink/data/telemetry", payload=output_payload, qos=0, retain=False)
    client.publish(topic="rtk/rtk_base"+mqtt_username+"/mqtt_server/avilink", payload=output_payload, qos=0, retain=False)
          

############################################## AVILON UBX PROTOCOL DECODE###########################################################
AVILON_GPS_MODULE_BYTE = 0x04
#  0xa4 for x5, 0xa6 for x20p
AVILON_GPS_BYTE =  0xA4
AVILON_RTK_BYTE =  0xB4
AVILON_BATT_BYTE = 0xC4
AVILON_MAG_BYTE =  0xD4
AVILON_GPS_EXT_BYTE =  0xE4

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
	accLength = attr.ib(type=int, default=0)
	gSpeed = attr.ib(type=int, default=0)
	relheading = attr.ib(type=int, default=0)
	flag = attr.ib(type=int, default=0)
	accheading = attr.ib(type=int, default=0)
	accN = attr.ib(type=int, default=0)
	accE = attr.ib(type=int, default=0)
	accD = attr.ib(type=int, default=0)
	relPosLength = attr.ib(type=int, default=0)
	relPosN = attr.ib(type=int, default=0)
	relPosE = attr.ib(type=int, default=0)
	relPosD = attr.ib(type=int, default=0)
	relPosHPN = attr.ib(type=int, default=0)
	relPosHPE = attr.ib(type=int, default=0)
	relPosHPD = attr.ib(type=int, default=0)
	reserved10 = attr.ib(type=int, default=0)
	flags = attr.ib(type=int, default=0)
	valid = attr.ib(type=int, default=0)
	active = attr.ib(type=int, default=0)
	svin_type = attr.ib(type=int, default=0)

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

			rtk_status_pkt.accLength = int.from_bytes(decode.buffer[2:2+4], byteorder='little', signed=False)
			rtk_status_pkt.gSpeed = int.from_bytes(decode.buffer[6:6+4], byteorder='little', signed=False)
			rtk_status_pkt.relheading = int.from_bytes(decode.buffer[10:10+4], byteorder='little', signed=True)
			rtk_status_pkt.flag = int.from_bytes(decode.buffer[14:14+4], byteorder='little', signed=False)
			rtk_status_pkt.accheading = int.from_bytes(decode.buffer[18:18+4], byteorder='little', signed=False)
			rtk_status_pkt.accN = int.from_bytes(decode.buffer[22:22+4], byteorder='little', signed=False)
			rtk_status_pkt.accE = int.from_bytes(decode.buffer[26:26+4], byteorder='little', signed=False)
			rtk_status_pkt.accD = int.from_bytes(decode.buffer[30:30+4], byteorder='little', signed=False)
			rtk_status_pkt.relPosLength = int.from_bytes(decode.buffer[34:34+4], byteorder='little', signed=True)
			rtk_status_pkt.relPosN = int.from_bytes(decode.buffer[38:38+4], byteorder='little', signed=True)
			rtk_status_pkt.relPosE = int.from_bytes(decode.buffer[42:42+4], byteorder='little', signed=True)
			rtk_status_pkt.relPosD = int.from_bytes(decode.buffer[46:46+4], byteorder='little', signed=True)
			rtk_status_pkt.relPosHPN = int.from_bytes(decode.buffer[50:50+1], byteorder='little', signed=True)
			rtk_status_pkt.relPosHPE = int.from_bytes(decode.buffer[51:51+1], byteorder='little', signed=True)
			rtk_status_pkt.relPosHPD = int.from_bytes(decode.buffer[52:52+1], byteorder='little', signed=True)
			rtk_status_pkt.reserved10 = int.from_bytes(decode.buffer[53:53+1], byteorder='little', signed=False)
			rtk_status_pkt.flags = int.from_bytes(decode.buffer[54:54+1], byteorder='little', signed=False)
			rtk_status_pkt.valid = int.from_bytes(decode.buffer[55:55+1], byteorder='little', signed=False)
			rtk_status_pkt.active = int.from_bytes(decode.buffer[56:56+1], byteorder='little', signed=False)
			rtk_status_pkt.svin_type = int.from_bytes(decode.buffer[57:57+1], byteorder='little', signed=False)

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
		CK_A = np.uint8(CK_A & 0xFF)
		CK_B = np.uint8(CK_B & 0xFF)
		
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
ser_gps = serial.Serial('/dev/ttyUSB0', 460800)

def rkt_gps_decoder(client_pad, client_rtk):

	hz_counter = {'gps': 0, 'rtk': 0, 'mag': 0, 'batt': 0, 'ext': 0}
	hz_timer = time.time()

	while True:

		waiting = ser_gps.in_waiting
		if waiting == 0:
			waiting = 1
		chunk = ser_gps.read(waiting)

		now = time.time()
		if now - hz_timer >= 1.0:
			print(f"Hz: gps={hz_counter['gps']} rtk={hz_counter['rtk']} mag={hz_counter['mag']} batt={hz_counter['batt']} ext={hz_counter['ext']}")
			hz_counter = {'gps': 0, 'rtk': 0, 'mag': 0, 'batt': 0, 'ext': 0}
			hz_timer = now

		for rx_gps_byte in chunk:

			ret = decode(rx_gps_byte)

			if ret == AVILON_GPS_BYTE:
				hz_counter['gps'] += 1
				if gps_module_update_flag.avilon_gps_prec >= 1:
					gps_module_update_flag.avilon_gps_prec = 0
					pass


					# client_rtk.publish(topic="rtk/"+'rtk_base'+mqtt_username+"/mqtt_server/avilink", payload=send_buff, qos=0, retain=False)

			elif ret == AVILON_MAG_BYTE:
				hz_counter['mag'] += 1
				if gps_module_update_flag.avilon_mag_prec >= 1:
					gps_module_update_flag.avilon_mag_prec = 0
					send_buff, length = avi.pack_mag_raw_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
						mag_status_pkt.heading_no_cali,
						mag_status_pkt.x,
						mag_status_pkt.y,
						mag_status_pkt.z)

					# print(mag_status_pkt)

					# client_rtk.publish(topic="rtk/"+'rtk_base'+mqtt_username+"/mqtt_server/avilink", payload=send_buff, qos=0, retain=False)

			elif ret == AVILON_BATT_BYTE:
				hz_counter['batt'] += 1
				if gps_module_update_flag.avilon_batt_prec >= 1:
					gps_module_update_flag.avilon_batt_prec = 0


					output_payload = bytearray()
					send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
																			0,
																			1,
																			30,
																			0,
																			0)

					output_payload = output_payload + send_buff

					send_buff, length = avi.pack_battery_status_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
											batt_status_pkt.v_batt,
											batt_status_pkt.dummy1,
											batt_status_pkt.dummy2,
											batt_status_pkt.dummy3)
					output_payload = output_payload + send_buff

					# print(batt_status_pkt)

					# client_rtk.publish(topic="rtk/"+'rtk_base'+mqtt_username+"/mqtt_server/avilink", payload=output_payload, qos=0, retain=False)

			elif ret == AVILON_RTK_BYTE:
				hz_counter['rtk'] += 1
				if gps_module_update_flag.avilon_rtk_prec >= 1:
					gps_module_update_flag.avilon_rtk_prec = 0

					send_buff, length = avi.pack_rtk_ext_info_pkt(avilink.AVILINK_COMPONENT_ID_RTK_STATION,
																  rtk_status_pkt.accLength,
																  rtk_status_pkt.gSpeed,
																  rtk_status_pkt.relheading,
																  rtk_status_pkt.flag,
																  rtk_status_pkt.accheading,
																  rtk_status_pkt.accN,
																  rtk_status_pkt.accE,
																  rtk_status_pkt.accD,
																  rtk_status_pkt.relPosLength,
																  rtk_status_pkt.relPosN,
																  rtk_status_pkt.relPosE,
																  rtk_status_pkt.relPosD,
																  rtk_status_pkt.relPosHPN,
																  rtk_status_pkt.relPosHPE,
																  rtk_status_pkt.relPosHPD,
																  rtk_status_pkt.reserved10,
																  rtk_status_pkt.flags,
																  rtk_status_pkt.valid,
																  rtk_status_pkt.active,
																  rtk_status_pkt.svin_type)

					# print(rtk_status_pkt)

					# client_rtk.publish(topic="rtk/"+'rtk_base'+mqtt_username+"/mqtt_server/avilink", payload=send_buff, qos=0, retain=False)

			elif ret == AVILON_GPS_EXT_BYTE:
				hz_counter['ext'] += 1
				if gps_module_update_flag.avilon_gps_ext_prec >= 1:
					gps_module_update_flag.avilon_gps_ext_prec = 0
					# print(gps_extension_pkt)


# Load the YAML file
with open('./config.yaml', 'r') as file:
	data = yaml.safe_load(file)

mqtt_username = data['fc_info']['displayserial36']
pw = data['fc_info']['coreserial36']

broker_address = data['mqtt']['host']
port = data['mqtt']['port']
print('Connect as:', mqtt_username, pw, broker_address, port)

##########################################################################################

def on_connect_landingPad(client, userdata, flags, rc):
    print("🍏 message topic: ", message.topic,rc)

def on_message_landingPad(client, userdata, message):
    print(datetime.utcnow().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3], "🍏 message topic: ", message.topic)
    if message.topic == 'Security/system_info/time':
        client.server_latency = get_utc_time()-int(message.payload)
        client.server_alive = True

landingPad_device_name = 'landing_platform2JGMYT9F34N' 
landingPad_device_pw = '9XHKI9P44HU0NJAOJZ5DGTR29D9EZTGLNB'

mqtt_landingPad = mqtt.Client(mqtt_username+"_landingPad")
mqtt_landingPad.username_pw_set(username='landing_platform'+mqtt_username,password=pw)
mqtt_landingPad.tls_set("/usr/lib/ssl/certs/ca-certificates.crt")
mqtt_landingPad.tls_insecure_set(True)

mqtt_landingPad.on_message = on_message_landingPad
mqtt_landingPad.on_connect = on_connect_landingPad
try:
    mqtt_landingPad.connect(broker_address, int(port), keepalive=5) #connect to broker
except:
    time.sleep(1)
    print('🍏 mqtt_landingPad connection failed')
mqtt_landingPad.loop_start()
print('Starting rounting 🍏 mqtt_landingPad to server')


##########################################################################################

def on_message_rtkStation(client, userdata, flags, rc):
    print("🍓 message topic: ", message.topic,rc)

def on_connect_rtkStation(client, userdata, message):
    print(datetime.utcnow().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3], "🍓 message topic: ", message.topic)
    if message.topic == 'Security/system_info/time':
        client.server_latency = get_utc_time()-int(message.payload)
        client.server_alive = True

mqtt_rtkStation = mqtt.Client(mqtt_username+"_rtkStation")
mqtt_rtkStation.username_pw_set(username='rtk_base'+mqtt_username,password=pw)
mqtt_rtkStation.tls_set("/usr/lib/ssl/certs/ca-certificates.crt")
mqtt_rtkStation.tls_insecure_set(True)

mqtt_rtkStation.on_message = on_message_rtkStation
mqtt_rtkStation.on_connect = on_connect_rtkStation
try:
    mqtt_rtkStation.connect(broker_address, int(port), keepalive=5) #connect to broker
except:
    time.sleep(1)
    print('🍓 mqtt_rtkStation connection failed')
mqtt_rtkStation.loop_start()
print('Starting rounting 🍓 mqtt_rtkStation to server')


while True:
    rkt_gps_decoder(mqtt_landingPad, mqtt_rtkStation)
	
