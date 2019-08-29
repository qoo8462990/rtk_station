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

def get_utc_time():
    return int(datetime.datetime.now(tz=pytz.utc).timestamp() * 10000)

def convertIpToInt(ip):
    return sum([int(ipField) << 8*index for index, ipField in enumerate(reversed(ip.split('.')))])

conf = configuration.avicon_computer()
avi = avilink.Monitor() 
packet = avilink.AviLinkPacket()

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




#########################################################################################################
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




###################################### serial port init #############################################################################

# gps serial port
ser_gps = serial.Serial('/dev/ttyS1', 57600)

if conf.enable_4g:
	# 4g serial port
	_4g_start_port  = 2
	while True:
		time.sleep(1)
	
		_4g_usb_port = '/dev/ttyUSB'+str(_4g_start_port)
		try:
			print("trying to open 4G port.." + _4g_usb_port)
			ser_try_4G_port1 = serial.Serial(
					port=_4g_usb_port,
					baudrate=115200,
					parity=serial.PARITY_NONE,
					stopbits=serial.STOPBITS_ONE,
					bytesize=serial.EIGHTBITS,
					timeout=1
			)
			break;
		except serial.SerialException:
			_4g_start_port = _4g_start_port+1
	
	# reset 4g dongle / release sim card, wrong ttyUSB
	ser_try_4G_port1.write(bytes(b'AT+QPOWD\r'))
	ser_try_4G_port1.close()
	print('reset 4G dongle')
	
	# wait for 4g reset / ttyUSB disappear
	while True:
	        time.sleep(1)
	        print('Waiting 4G dongle sleep...')
	        # 4g hardware disconnect check
	        _4g_avlive_port2 = os.path.exists(_4g_usb_port)
	        if _4g_avlive_port2 == False :
	        	print('4g is going to RESTART')
	        	break
	
	time.sleep(1)    	
	
	# wait for 4g start / it should be ttyUSB2
	while True:
	        time.sleep(1)
	        print('Checking 4G dongle alive ?')
	        # 4g hardware disconnect check
	        _4g_avlive_port2 = os.path.exists('/dev/ttyUSB2')
	        if _4g_avlive_port2 == True :
	        	print('4g dongle WAKE')
	        	break
	
	ser_try_4G_port1 = serial.Serial(
					port='/dev/ttyUSB2',
					baudrate=115200,
					parity=serial.PARITY_NONE,
					stopbits=serial.STOPBITS_ONE,
					bytesize=serial.EIGHTBITS,
					timeout=1
			)

	# time.sleep(3)
	os.system('sudo systemctl restart 4g_online.service')
	os.system('sudo systemctl restart 4g_ppp_replace.service')
else:
	os.system('sudo systemctl stop 4g_online.service')

# apply google dns
# Define file params
# os.umask(0o000)
# with open(os.open('/etc/resolv.conf', os.O_CREAT | os.O_WRONLY, 0o777), 'w') as fh:
# 	fh.write('nameserver 192.168.1.1\nnameserver 1.1.1.1\nnameserver 1.0.0.1\n')

print('************************** Start Landing Platform Broadcast **************************')

def gps_rtk_listener():

	while True:
	
		rx_gps_byte = int.from_bytes(ser_gps.read(), byteorder='little', signed=False)
		# gps_module_update_flag.precalar += decode(rx_byte)
		# if gps_module_update_flag.precalar >= 30 and gps_module_update_flag.UBXposLLH_0x02 == 1 and gps_module_update_flag.UBXsol_0x06 == 1 and gps_module_update_flag.UBXvelned_0x12 ==1:
		ret = decode(rx_gps_byte)
		if ret == AVILON_GPS_BYTE:
			if gps_module_update_flag.avilon_gps_prec >= 10:
				gps_module_update_flag.avilon_gps_prec = 0
				send_buff, length = avi.pack_landing_platform_gps_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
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
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)
	
				# print(gps_status_pkt)
	
		elif ret == AVILON_MAG_BYTE:
	
			if gps_module_update_flag.avilon_mag_prec >= 100:
				gps_module_update_flag.avilon_mag_prec = 0
				send_buff, length = avi.pack_landing_platform_mag_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
					mag_status_pkt.heading_no_cali,
					mag_status_pkt.x,
					mag_status_pkt.y,
					mag_status_pkt.z)
	
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)
	
				# print(mag_status_pkt)

def serial_wifi_sending():
	tic = 0
	toc = 0

	while True:
		# internet_lost_handle
		toc = get_utc_time()
		if (toc - tic) > 10000: 

			send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
                                                            0,
                                                            conf.enable_4g,
			                                                0,
			                                                0,
			                                                0,
			                                                0)
			# ser.write(send_buff)
			# print(binascii.hexlify(send_buff))
			if conf.is_unix_udp:
				client1.sendall(send_buff)
			else:
				client1.sendto(send_buff, client1_address)
			
			tic = get_utc_time()

def serial_4g_send_at():
	tic = 0
	toc = 0
	enable_4g_send_at = True

	while True:
		# internet_lost_handle
		toc = get_utc_time()
		if (toc - tic) > 10000: 

			if enable_4g_send_at:
				try:
					ser_try_4G_port1.write(bytes(b'AT+CSQ\r'))
				except serial.SerialException:
					enable_4g_send_at = False
	
				try:
					print('AT send AT+CPIN?')
					ser_try_4G_port1.write(bytes(b'AT+CPIN?\r'))
				except serial.SerialException:
					enable_4g_send_at = False
	
			
			tic = get_utc_time()



def serial_4g_receive():

	rx_buffer = bytearray()
	while True: 

		rx_buffer = ser_try_4G_port1.readline()
		at_command = str(rx_buffer, encoding = "utf-8")
		at_command_info = at_command.split( )
		print(at_command)


		if len(at_command_info) == 2: # csq len
			if at_command_info[0] == '+CSQ:':
				csq_value = at_command_info[1].split(",")
				# print('4G port1: ' + at_command_info[0],csq_value[0],csq_value[1])
				
       	
				send_buff, length = avi.pack_internet_info_pkt(avilink.AVILINK_COMPONENT_ID_Landing_Platform,
            	                                                0,
            	                                                conf.enable_4g,
				                                                int(csq_value[0]),
				                                                int(csq_value[1]),
				                                                0,
				                                                0)
				# ser.write(send_buff)
				# print(binascii.hexlify(send_buff))
				if conf.is_unix_udp:
					client1.sendall(send_buff)
				else:
					client1.sendto(send_buff, client1_address)
				# mqtt_client1.publish(topic="Security/"+conf.device_name+"/mqtt_server/avilink", payload=send_buff, qos=2, retain=False)         
		
		if len(at_command_info) == 3: # CM ERROR MSG 
			if at_command_info[0] == '+CME' and at_command_info[1] == 'ERROR:':
				print('sim card error')
				# os.system('sudo systemctl stop serial_port.service')
				# ser_try_4G_port1.write(bytes(b'AT+CFUN=1\r'))
				# if conf.enable_4g_reconnect:
				# 	os.system('sudo reboot')
				# else:
				# 	os.system('sudo systemctl restart deploy.service')
				# ser_try_4G_port1.close()
		rx_buffer = bytearray()








if __name__ == '__main__':

	p1 = Process(target=gps_rtk_listener).start()

	if conf.enable_4g:
		print('connecting using lte')
		p2 = Process(target=serial_4g_send_at).start()
		p3 = Process(target=serial_4g_receive).start()
	else:
		print('connecting using wifi')
		p4 = Process(target=serial_wifi_sending).start()
