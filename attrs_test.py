import attr


@attr.s
class AviLinkPacket(object):
	crc32 = attr.ib(type=int)
	start = attr.ib(type=int)
	op= attr.ib(type=int)
	length= attr.ib(type=int)
	sender_id= attr.ib(type=int)
	receiver_id= attr.ib(type=int)
	id= attr.ib(type=int)
	payload = attr.ib(type=bytearray)

test = AviLinkPacket(1,2,3,4,5,6,7,bytearray())