import paho.mqtt.client as mqtt
import time
import socket
socket.gethostbyname(socket.gethostname())
cnt = 0
def on_message(client2, userdata, message):
	global cnt
	print("message received: ", message.payload)
	print("message topic: ", message.topic)
	print("message qos: ", message.qos)
	print("message retain flag: ", message.retain)
	print("count:",cnt)
	cnt = cnt+1

broker_address = "139.162.123.182"
client2 = mqtt.Client("GCS222222")
client2.on_message = on_message
client2.connect(broker_address)

# client2.loop_start()
# client2.subscribe("Topic's name")
# client2.loop_stop()
client2.loop_start()
# client2.subscribe("landing_platform/broadcast_msg")
client2.subscribe("avicon/fcu_to_gcs_debug")
while True:
	


	# Does nothing, but smiling at you :)
	pass