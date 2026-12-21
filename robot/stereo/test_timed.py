import unittest
from timed_depth import Stream, HEADER, FRAME


def packet(seq,local,pi,camera=2):
    return HEADER.pack(b'KTD1',camera,seq,FRAME,local,pi)+bytes(FRAME)


class Timed(unittest.TestCase):
    def test_rollover(self):
        stream = Stream(2)
        stream.accept(packet(2**32-1,20000,800000),900000)
        self.assertEqual(stream.accept(packet(0,53000,833000),930000),bytes(FRAME))

    def test_rejection(self):
        first = packet(1,20000,800000)
        for data in (first,first[:-1],packet(2,53000,833000,1),
                     packet(2,53000,849000),packet(2,53000,799000),
                     packet(2,19999,801000),packet(2,300000,1080000),
                     packet(2,10000,500000)):
            stream = Stream(2)
            stream.accept(first,900000)
            with self.assertRaises(ValueError):
                stream.accept(data,950000)
