import unittest

from wmas_ref.codec_pack import (
    anchor_lut,
    anchor_quantize,
    anchor_widths,
    pack_dl_mode0,
    pack_ul,
    unpack_dl_mode0,
)


class TestCodecPack(unittest.TestCase):
    def test_dl_mode0_roundtrip_and_single_bit_coverage(self) -> None:
        pkt = pack_dl_mode0(
            mode_id=0,
            anchor_val=1234,
            b0_mid_e=5,
            b0_mid_q=[1, -2, 3, -4, 5, -6],
            b0_side_e=7,
            b0_side_q=[-10, 20, -30, 40, -50, 60],
            b1_mid_q=[10, -20, 30, -40, 50, -60],
            b1_side_q=[-1, 2, -3, 4, -5, 6],
            b2_mid_q=[1, -1, 2, -2, 3, -3],
            b2_side_q=[-1, 0, 1, 0, -1, 1],
        )
        self.assertEqual(len(pkt), 384)
        dec = unpack_dl_mode0(pkt)
        self.assertTrue(all(dec["crc_ok"].values()))
        self.assertEqual(dec["b0_mid"], (5, [1, -2, 3, -4, 5, -6]))
        self.assertEqual(dec["b0_side"], (7, [-10, 20, -30, 40, -50, 60]))

        for pos in range(384):
            bad = pkt[:]
            bad[pos] ^= 1
            ok = unpack_dl_mode0(bad)["crc_ok"]
            if pos < 30:
                self.assertFalse(ok["hdr"])
            elif pos < 240:
                self.assertFalse(ok["b0"])
            elif pos < 340:
                self.assertFalse(ok["b1"])
            elif pos < 374:
                self.assertFalse(ok["b2"])
            elif pos < 378:
                self.assertFalse(ok["b3"])
            else:
                self.assertTrue(all(ok.values()))

    def test_padding_ul_and_anchor_lut(self) -> None:
        pkt_pad = pack_dl_mode0(0, 0, 0, [0] * 6, 0, [0] * 6, [0] * 6, [0] * 6, [0] * 6, [0] * 6, pad_bits=42)
        self.assertEqual(len(pkt_pad), 426)
        ul = pack_ul(0x123, [0] * 6, [0] * 6, [0] * 6, pad_bits=13)
        self.assertEqual(len(ul), 187)
        self.assertEqual(anchor_widths([10, 6, 3, 2, 0, 0]), [4, 4, 3, 3])
        lut = anchor_lut(4, 10)
        self.assertEqual(len(lut), 16)
        self.assertEqual(lut[0], 1 << 10)
        idx, qv = anchor_quantize(lut[5], lut)
        self.assertEqual((idx, qv), (5, lut[5]))


if __name__ == "__main__":
    unittest.main()
