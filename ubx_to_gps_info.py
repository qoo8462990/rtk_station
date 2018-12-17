import paho.mqtt.client as mqtt
import time
import serial
import binascii
import crcmod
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
	print("waiting internet...")
	pass


LINK_START_BYTE = b'\x77'
LINK_OPERATION_COMMAND = b'\xaa'
LINK_OPERATION_RESPONSE = b'\xab'
LINK_OPERATION_BROADCAST = b'\xac'
LINK_ID_APP = b'\xFF'
LINK_ID_HGPS = b'\x01'
LINK_ID_LANDING_PLATFORM = b'\x05'
LINK_ID_NONE = b'\x00'
crc32_func = crcmod.mkCrcFun(0x104c11db7, initCrc=0xFFFFFFFF, xorOut=0, rev=False)
verbose = False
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

AVILINK_GPS_RAW_PKT_LEN =  (40).to_bytes(1,byteorder='little', signed=False)
AVILINK_GPS_RAW_PKT_ID = b'\x19'
# verbose = True
def generate_avilink_gps_raw_pkt(fix_type,
								numSV,
								lon,
								lat,
								height,
								hAcc,
								vAcc,
								VN,
								VE,
								VD,
								sAcc,
								pDOP):
	
	packet_start = bytearray(LINK_START_BYTE)
	packet_op = bytearray(LINK_OPERATION_BROADCAST)
	packet_len = bytearray(AVILINK_GPS_RAW_PKT_LEN)
	packet_sender_id = bytearray(LINK_ID_LANDING_PLATFORM)
	packet_receiver_id = bytearray(LINK_ID_NONE)
	packet_packet_id = bytearray(AVILINK_GPS_RAW_PKT_ID)


	packet_payload = bytearray((fix_type).to_bytes(1,byteorder='little', signed=False))+ \
	bytearray((numSV).to_bytes(1,byteorder='little', signed=False))+ \
	bytearray((lon).to_bytes(4,byteorder='little', signed=True))+ \
	bytearray((lat).to_bytes(4,byteorder='little', signed=True))+ \
	bytearray((height).to_bytes(4,byteorder='little', signed=True))+\
	bytearray((hAcc).to_bytes(4,byteorder='little', signed=False))+\
	bytearray((vAcc).to_bytes(4,byteorder='little', signed=False))+\
	bytearray((VN).to_bytes(4,byteorder='little', signed=True))+\
	bytearray((VE).to_bytes(4,byteorder='little', signed=True))+\
	bytearray((VD).to_bytes(4,byteorder='little', signed=True))+\
	bytearray((sAcc).to_bytes(4,byteorder='little', signed=False))+\
	bytearray((pDOP).to_bytes(2,byteorder='little', signed=False))
	t  = packet_start+packet_op+packet_len+packet_sender_id+packet_receiver_id+packet_packet_id+packet_payload
	
	packet_crc32 = crc32_func(crc32_padding(t[1:])).to_bytes(4,byteorder='little', signed=False)
	full_packet = t+packet_crc32
	if verbose == True:
		print("crc32:",binascii.hexlify(packet_crc32))
		print("fullpacket:",binascii.hexlify(full_packet))
	
	return full_packet

UBX_SYNC1_BYTE = 0xb5
UBX_SYNC2_BYTE = 0x62

ser = serial.Serial('/dev/landing_platform_serial', 115200, timeout = 1)
UBX_PARSE_STATE_IDLE = 0
UBX_PARSE_STATE_GOT_SYNC1 = 1
UBX_PARSE_STATE_GOT_SYNC2 = 2
UBX_PARSE_STATE_GOT_CLASS =3
UBX_PARSE_STATE_GOT_ID = 4
UBX_PARSE_STATE_GOT_LEN_LOW = 5
UBX_PARSE_STATE_GOT_LEN_HIGH = 6
UBX_PARSE_STATE_GOT_PAYLOAD = 7
UBX_PARSE_STATE_GOT_CK_A = 8
UBX_PARSE_STATE_GOT_CK_B = 9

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
def decode(b):
	if decode.parse_state == UBX_PARSE_STATE_IDLE:
		if b == UBX_SYNC1_BYTE:
			decode.idx = 0
			decode.pkt_len = 0
			decode.parse_state = UBX_PARSE_STATE_GOT_SYNC1
			decode.buffer= bytearray()
			decode.buffer.append(b)
			decode.idx = decode.idx + 1
			# print(" UBX_PARSE_STATE_IDLE");

	elif decode.parse_state == UBX_PARSE_STATE_GOT_SYNC1:
		# print(" UBX_PARSE_STATE_GOT_SYNC1");
		if b == UBX_SYNC2_BYTE:
			decode.parse_state = UBX_PARSE_STATE_GOT_SYNC2
			decode.buffer.append(b)
			decode.idx = decode.idx +1
		else:
			decode.parse_state = UBX_PARSE_STATE_IDLE

	elif decode.parse_state == UBX_PARSE_STATE_GOT_SYNC2 :
		# print(" UBX_PARSE_STATE_GOT_SYNC2")
		
		decode.buffer.append(b)
		decode.idx = decode.idx +1
		if decode.idx == 6:
			# len_array =bytearray()
			# len_array.append(bytes(decode.buffer[4]))
			# len_array.append(bytes(decode.buffer[5]))

			decode.pkt_len = int.from_bytes(decode.buffer[4:6], byteorder='little', signed=False)
			decode.parse_state = UBX_PARSE_STATE_GOT_LEN_HIGH
			# print("decode.pkt_len:", decode.pkt_len, "decode.buffer[4:6]",decode.buffer[:], "idx",decode.idx)

	elif decode.parse_state == UBX_PARSE_STATE_GOT_LEN_HIGH :
		
		decode.buffer.append(b)
		decode.idx = decode.idx +1

		if decode.idx == decode.pkt_len+6:
			decode.parse_state = UBX_PARSE_STATE_GOT_PAYLOAD

	elif decode.parse_state == UBX_PARSE_STATE_GOT_PAYLOAD:
		
		# print(binascii.hexlify(decode.buffer[:]))
		decode.parse_state = UBX_PARSE_STATE_IDLE

		#0x01 0x07
		if decode.buffer[2] == 0x01 and decode.buffer[3] == 0x07:
			# print(binascii.hexlify(decode.buffer[:]))
			
			ubx_pvt.fixtype 	= decode.buffer[20+6]
			ubx_pvt.sv_num		=decode.buffer[23+6]
			ubx_pvt.long		= int.from_bytes(decode.buffer[24+6:28+6], byteorder='little', signed=True)
			ubx_pvt.lat			= int.from_bytes(decode.buffer[28+6:32+6], byteorder='little', signed=True)
			ubx_pvt.height		=int.from_bytes(decode.buffer[32+6:36+6], byteorder='little', signed=True)
			ubx_pvt.hAcc		=int.from_bytes(decode.buffer[40+6:44+6], byteorder='little', signed=False)
			ubx_pvt.vAcc		=int.from_bytes(decode.buffer[44+6:48+6], byteorder='little', signed=False)
			ubx_pvt.vn		=int.from_bytes(decode.buffer[48+6:52+6], byteorder='little', signed=True)
			ubx_pvt.ve		=int.from_bytes(decode.buffer[52+6:56+6], byteorder='little', signed=True)
			ubx_pvt.vd		=int.from_bytes(decode.buffer[56+6:60+6], byteorder='little', signed=True)
			ubx_pvt.sAcc		=int.from_bytes(decode.buffer[68+6:72+6], byteorder='little', signed=False)
			ubx_pvt.hDOP		=int.from_bytes(decode.buffer[76+6:78+6], byteorder='little', signed=False)
			
			print("ubx_pvt.sv_num",ubx_pvt.sv_num)
			print("ubx_pvt.fixtype",ubx_pvt.fixtype)
			print("ubx_pvt.long	",ubx_pvt.long	)
			print("ubx_pvt.lat		",ubx_pvt.lat		)
			print("ubx_pvt.height",ubx_pvt.height)
			print("ubx_pvt.hAcc	",ubx_pvt.hAcc	)
			print("ubx_pvt.vAcc	",ubx_pvt.vAcc	)
			print("ubx_pvt.vn		",ubx_pvt.vn		)
			print("ubx_pvt.ve		",ubx_pvt.ve		)
			print("ubx_pvt.vd		",ubx_pvt.vd		)
			print("ubx_pvt.sAcc	",ubx_pvt.sAcc	)
			print("ubx_pvt.hDOP	",ubx_pvt.hDOP	)
			print("====")
			return 1
	elif decode.parse_state == UBX_PARSE_STATE_GOT_CK_A:
		pass 
	elif decode.parse_state == UBX_PARSE_STATE_GOT_CK_B:
		pass 

decode.parse_state = UBX_PARSE_STATE_IDLE
decode.buffer = []
decode.idx = 0
decode.pkt_len = 0

broker_address = "139.162.123.182"
client1 = mqtt.Client("landing_platform_"+hex(uuid.getnode()))
client1.username_pw_set(username="avilon_server",password="avilon20180609")
client1.connect(broker_address)
# client1.subscribe("landing_platform/broadcast_msg")
client1.loop_start()

while True:
	
	rx_byte = int.from_bytes(ser.read(), byteorder='little', signed=False)
	if decode(rx_byte) == 1:
		pkt_raw = generate_avilink_gps_raw_pkt(ubx_pvt.fixtype,
									ubx_pvt.sv_num,
									ubx_pvt.long,
									ubx_pvt.lat,	
									ubx_pvt.height,
									ubx_pvt.hAcc,	
									ubx_pvt.vAcc,	
									ubx_pvt.vn,		
									ubx_pvt.ve,	
									ubx_pvt.vd,		
									ubx_pvt.sAcc,	
									ubx_pvt.hDOP)
		
		client1.publish(topic="landing_platform/broadcast_msg", payload=pkt_raw)
		print("send!")
	# if rx_byte == UBX_SYNC1_BYTE:
	# 	print("")
	# print(hex(rx_byte), end = " ")
	
	

client1.loop_stop()
ser.close()
