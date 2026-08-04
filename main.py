import math
import serial
import ssl
import time
import yaml
import paho.mqtt.client as mqtt
import avilink
from threading import Thread
from queue import Queue
from gps_hub_decoder import GpsHubDecoder, PKT_GPS, PKT_RTK, PKT_MAG, PKT_BATT, PKT_GPS_EXT

avi = avilink.Monitor()

# Load config
with open('/home/avilon/rtk_station/config.yaml', 'r') as file:
    data = yaml.safe_load(file)

mqtt_username = data['fc_info']['displayserial36']
pw = data['fc_info']['coreserial36']
broker_address = data['mqtt']['host']
port = data['mqtt']['port']
self_sign_cert = data['mqtt'].get('self_sign_certificate', False)
self_sign_cert_path = data['mqtt'].get('self_sign_certificate_path')
print('Connect as:', mqtt_username, pw, broker_address, port)

######################### MQTT landing pad #########################

def on_connect_landingPad(client, userdata, flags, rc):
    print("landing pad connected, rc:", rc)

mqtt_landingPad = mqtt.Client(mqtt_username + "_landingPad")
mqtt_landingPad.username_pw_set(username='landing_platform' + mqtt_username, password=pw)
if self_sign_cert:
    mqtt_landingPad.tls_set(cert_reqs=ssl.CERT_NONE)
    mqtt_landingPad.tls_insecure_set(True)
else:
    mqtt_landingPad.tls_set("/etc/ssl/certs/ca-certificates.crt")
mqtt_landingPad.on_connect = on_connect_landingPad
try:
    mqtt_landingPad.connect(broker_address, int(port), keepalive=5)
except:
    time.sleep(1)
    print('mqtt_landingPad connection failed')
mqtt_landingPad.loop_start()

######################### MQTT rtk station #########################

def on_connect_rtkStation(client, userdata, flags, rc):
    print("rtk station connected, rc:", rc)

mqtt_rtkStation = mqtt.Client(mqtt_username + "_rtkStation")
mqtt_rtkStation.username_pw_set(username='rtk_base' + mqtt_username, password=pw)
if self_sign_cert:
    mqtt_rtkStation.tls_set(cert_reqs=ssl.CERT_NONE)
    mqtt_rtkStation.tls_insecure_set(True)
else:
    mqtt_rtkStation.tls_set("/etc/ssl/certs/ca-certificates.crt")
mqtt_rtkStation.on_connect = on_connect_rtkStation
try:
    mqtt_rtkStation.connect(broker_address, int(port), keepalive=5)
except:
    time.sleep(1)
    print('mqtt_rtkStation connection failed')
mqtt_rtkStation.loop_start()

######################### publishers #########################

def landing_platform_publisher(client, gps, _rtk):
    output_payload = bytearray()

    # gps['heading'] is in milli-deg (0.001 deg per LSB, e.g. 37.8 deg = 37800)
    heading_deg = gps['heading'] * 1e-3

    # shift GPS antenna position to the actual landing point, rotated by platform heading
    lat, lon = apply_ne_offset(gps['lat'], gps['lon'],
                               LANDING_OFFSET_NORTH_M, LANDING_OFFSET_EAST_M,
                               heading_deg)

    send_buff, _ = avi.pack_landing_platform_gps_pkt(
        avilink.AVILINK_COMPONENT_ID_Landing_Platform,
        gps['itow'], lon, lat, gps['hMSL'], gps['heading'],
        gps['velN'], gps['velE'], gps['velD'],
        gps['pAcc'], gps['vAcc'], gps['numSV'], gps['gpsFix'])
    output_payload += send_buff

    send_buff, _ = avi.pack_battery_status_pkt(
        avilink.AVILINK_COMPONENT_ID_Landing_Platform, 2520, 0, 0, 0)
    output_payload += send_buff

    send_buff, _ = avi.pack_internet_info_pkt(
        avilink.AVILINK_COMPONENT_ID_Landing_Platform, 0, 1, 30, 0, 0)
    output_payload += send_buff

    client.publish(
        topic="Security/landing_platform" + mqtt_username + "/mqtt_server/avilink/data/telemetry",
        payload=output_payload, qos=0, retain=False)


def rtk_base_publisher(client, gps):
    output_payload = bytearray()

    send_buff, _ = avi.pack_landing_platform_gps_pkt(
        avilink.AVILINK_COMPONENT_ID_RTK_STATION,
        gps['itow'], gps['lon'], gps['lat'], gps['hMSL'], gps['heading'],
        gps['velN'], gps['velE'], gps['velD'],
        gps['pAcc'], gps['vAcc'], gps['numSV'], gps['gpsFix'])
    output_payload += send_buff

    send_buff, _ = avi.pack_battery_status_pkt(
        avilink.AVILINK_COMPONENT_ID_RTK_STATION, 2520, 0, 0, 0)
    output_payload += send_buff

    send_buff, _ = avi.pack_internet_info_pkt(
        avilink.AVILINK_COMPONENT_ID_RTK_STATION, 0, 1, 30, 0, 0)
    output_payload += send_buff

    client.publish(
        topic="rtk/rtk_base" + mqtt_username + "/mqtt_server/avilink",
        payload=output_payload, qos=0, retain=False)

######################### rate config (divider) #########################
# Divider = how many GPS packets per 1 publish.
# e.g. divider=1 -> full rate, divider=5 -> 1/5 rate, divider=25 -> 1/25 rate

GPS_SOURCE_MODULE        = data['gps']['source_module']
LANDING_PLATFORM_DIVIDER = data['gps']['landing_platform_divider']
RTK_BASE_DIVIDER         = data['gps']['rtk_base_divider']
GPS_TIMEOUT_SEC          = data['gps']['timeout_sec']
GPS_YAW_OFFSET_DEG       = data['gps']['yaw_offset_deg']
SERIAL_DEVICE            = data['serial']['device']
SERIAL_BAUDRATE          = data['serial']['baudrate']
LANDING_OFFSET_NORTH_M   = data['landing_platform']['offset_north_m']
LANDING_OFFSET_EAST_M    = data['landing_platform']['offset_east_m']

# WGS84 equatorial radius (m). Flat-earth approx: <1 mm error for offsets under a few km.
_EARTH_R = 6378137.0

def apply_ne_offset(lat_1e7, lon_1e7, north_local, east_local, heading_deg):
    """Add a body-frame N/E offset (meters) to lat/lon (1e-7 deg), rotated by heading (deg cw from true north)."""
    h = math.radians(heading_deg)
    cos_h = math.cos(h)
    sin_h = math.sin(h)
    # rotate body-frame (forward, right) into world NED
    north_m = north_local * cos_h - east_local * sin_h
    east_m  = north_local * sin_h + east_local * cos_h

    lat_rad = lat_1e7 * 1e-7 * math.pi / 180.0
    lat_delta = north_m / _EARTH_R * (180.0 / math.pi) * 1e7
    lon_delta = east_m / (_EARTH_R * math.cos(lat_rad)) * (180.0 / math.pi) * 1e7
    return int(round(lat_1e7 + lat_delta)), int(round(lon_1e7 + lon_delta))

######################### publish worker thread #########################

publish_queue = Queue()
last_gps_time = time.time()
latest_rtk = {'heading': 0}

def publish_worker():
    landing_cnt = 0
    rtk_base_cnt = 0

    while True:
        msg = publish_queue.get()
        gps = msg['gps']
        rtk = msg['rtk']

        if time.time() - last_gps_time > GPS_TIMEOUT_SEC:
            landing_cnt = 0
            rtk_base_cnt = 0
            continue

        landing_cnt += 1
        if landing_cnt >= LANDING_PLATFORM_DIVIDER:
            landing_platform_publisher(mqtt_landingPad, gps, rtk)
            landing_cnt = 0

        rtk_base_cnt += 1
        if rtk_base_cnt >= RTK_BASE_DIVIDER:
            rtk_base_publisher(mqtt_landingPad, gps)
            rtk_base_cnt = 0

t = Thread(target=publish_worker, daemon=True)
t.start()

######################### main loop #########################

ser_gps = serial.Serial(SERIAL_DEVICE, SERIAL_BAUDRATE)
decoder = GpsHubDecoder()

hz_counter = {}
hz_timer = time.time()

while True:
    chunk = ser_gps.read(max(1, ser_gps.in_waiting))
    for pkt_type, module_id, data in decoder.feed(chunk):
        key = f"{pkt_type}[{module_id}]"
        hz_counter[key] = hz_counter.get(key, 0) + 1

        # store latest RTK from same module
        if pkt_type == PKT_RTK and module_id == (GPS_SOURCE_MODULE - 1):
            # relheading is i32 in 1e-5 deg units (u-blox UBX-NAV-RELPOSNED).
            # Apply yaw offset, wrap to [0, 360), and re-encode in milli-deg (1e-3)
            # for 0.001 deg resolution over the wire. Receiver must divide by 1000.
            heading_deg = (data['relheading'] * 1e-2 + GPS_YAW_OFFSET_DEG) % 360.0
            latest_rtk.update(data)
            latest_rtk['heading'] = int(round(heading_deg * 1000.0))

        # publish when selected GPS module is updated (GPS_SOURCE_MODULE 1-5 maps to module_id 0-4)
        if pkt_type == PKT_GPS and module_id == (GPS_SOURCE_MODULE - 1):
            last_gps_time = time.time()
            publish_queue.put({'gps': data, 'rtk': dict(latest_rtk)})

    now = time.time()
    if now - hz_timer >= 1.0:
        parts = [f"{k}={v}" for k, v in sorted(hz_counter.items())]
        print(f"Hz: {' | '.join(parts)}")
        hz_counter.clear()
        hz_timer = now
