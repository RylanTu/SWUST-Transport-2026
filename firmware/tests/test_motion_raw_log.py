"""主机离线验证原始记录器；不打开串口，不连接Jetson，不生成固件。"""
from pathlib import Path
import importlib.util
import io
import json
import struct
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("record_motion_raw", ROOT / "tools/record_motion_raw.py")
recorder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(recorder)


def packet(kind, payload, seq=1, stamp=0xFFFFFFFE, dropped=0):
    head = b"MR01" + bytes([kind, len(payload), 0, 0]) + struct.pack("<III", seq, stamp, dropped)
    data = head + payload
    return data + struct.pack("<H", recorder.crc16(data))


class RawTests(unittest.TestCase):
    def test_fragments_corruption_text_and_wrap(self):
        bad = bytearray(packet(4, b"bad"))
        bad[-1] ^= 0x80
        p = recorder.RawParser()
        stream = b"~POS:TIMEOUT\n" + packet(1, b"\x00\xffMR01", seq=0xFFFFFFFF) + bad + packet(4, b"\x55\x53\x00", seq=0, stamp=2)
        rows = []
        for byte in stream:
            rows += p.feed(bytes([byte]))
        self.assertEqual([x["sequence"] for x in rows], [0xFFFFFFFF, 0])
        self.assertEqual(rows[0]["payload_hex"], "00ff4d523031")
        self.assertEqual(p.bad_crc, 1)
        p.feed(b"x" * 100000)
        self.assertLessEqual(len(p.pending), 3)

    def test_lossless_save_before_interpretation(self):
        raw, index = io.BytesIO(), io.StringIO()
        data = b"\x00\xff~FAULT:NAV POS TIMEOUT\n\xfe\x80"
        recorder.save_chunk(raw, index, data, 1)
        recorder.save_chunk(raw, index, b"tail", 2)
        self.assertEqual(raw.getvalue(), data + b"tail")
        rows = [json.loads(x) for x in index.getvalue().splitlines()]
        self.assertEqual([x["offset"] for x in rows], [0, len(data)])
        self.assertEqual(rows[-1]["connection"], 2)

    def test_passive_open_has_no_device_writes_or_reset(self):
        class Link:
            def __init__(self, **kw):
                self.options = kw
            def open(self):
                assert self.dtr is False and self.rts is False
                self.opened = True
        class Serial:
            Serial = Link
        s = recorder.open_passive(Serial, "fake", 1000000)
        self.assertTrue(s.opened)
        self.assertTrue(s.options["exclusive"])
        self.assertIsNone(s.options["port"])

    def test_actual_firmware_ring_and_wire_format(self):
        harness = r'''
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static uint32_t now,mask,ipsr;
static unsigned sends,reenter,diagnostic_polls;
static FILE *wire;
uint32_t pwm_sample_millis(void) {return now;}
uint32_t __get_PRIMASK(void) {return mask;}
void __disable_irq(void) {mask=1;}
void __set_PRIMASK(uint32_t m) {mask=m;}
uint32_t __get_IPSR(void) {return ipsr;}
void can_driver_readonly_poll(void) {assert(!mask && !ipsr);diagnostic_polls++;}
#include "motion_raw_log.c"
void Serial_SendArray(uint8_t *p,uint16_t n) {
 assert(!mask && !ipsr && n<=70);
 if(reenter) {reenter=0;motion_raw_poll();}
 sends++;assert(fwrite(p,1,n,wire)==n);
}
int main(int argc,char **argv) {
 assert(argc==2);wire=fopen(argv[1],"wb");assert(wire);
 motion_raw_init();motion_raw_poll();assert(sends==1 && diagnostic_polls==1);
 ipsr=1;motion_raw_push(1,"\0\xff",2);motion_raw_poll();assert(sends==1);
 assert(diagnostic_polls==1);
 ipsr=0;mask=1;motion_raw_poll();assert(sends==1);mask=0;
 reenter=1;motion_raw_poll();assert(sends==2);
 for(unsigned i=0;i<128;i++) motion_raw_push(9,&i,sizeof(i));
 for(unsigned i=0;i<12;i++) motion_raw_push(9,"x",1);
 assert(count==128 && dropped==12);
 for(unsigned i=0;i<128;i++) motion_raw_poll();
 motion_raw_push(9,"after overflow",14);motion_raw_poll();assert(count==0);
 /* 未满一块的IMU尾部必须保存；时间回绕不影响超时冲刷。 */
 now=UINT32_MAX;motion_raw_imu_byte(0x55);motion_raw_imu_byte(0x12);
 now=1;motion_raw_poll();assert(imu_count==0);
 now=10;for(unsigned i=0;i<11;i++) motion_raw_imu_byte((uint8_t)i);
 motion_raw_poll();assert(count==0);
 /* 原始坏协议字节不能被算法校验丢掉。 */
 uint8_t can[8]={0x36,1,2,3,4,5,0,0xff};
 motion_raw_can(1,0x200,4,0,8,3,can,0,0);motion_raw_poll();
 motion_raw_can(2,0x201,4,0,8,1,can,17,23);motion_raw_poll();
 motion_raw_tx_result(1,0,1,17,23);motion_raw_poll();
 motion_raw_control(90.5f,89.25f,-3.5f,100,2500,1,2,1);motion_raw_poll();
 fclose(wire);assert(!mask);puts("raw logger ring / overflow / ISR / reentry / wrap passed");
}
'''
        with tempfile.TemporaryDirectory(dir=ROOT / "tmp") as d:
            d = Path(d)
            (d / "stm32f4xx.h").write_text("#include <stdint.h>\nuint32_t __get_PRIMASK(void);void __disable_irq(void);void __set_PRIMASK(uint32_t);uint32_t __get_IPSR(void);\n")
            (d / "raw.c").write_text(harness)
            exe = d / "raw.exe"
            subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-I", str(d),
                            "-I", str(ROOT / "firmware/system"), "-I", str(ROOT / "firmware/app"),
                            str(d / "raw.c"), "-o", str(exe)], check=True)
            subprocess.run([str(exe), str(d / "wire.bin")], check=True)
            p = recorder.RawParser()
            rows = p.feed((d / "wire.bin").read_bytes())
            self.assertEqual(p.bad_crc, 0)
            self.assertEqual(len(rows), 137)
            self.assertEqual(rows[130]["dropped"], 12)
            self.assertEqual(rows[130]["sequence"] - rows[129]["sequence"], 13)
            imu = [bytes.fromhex(x["payload_hex"])[8:] for x in rows if x["kind"] == 4]
            self.assertEqual(b"".join(imu), b"\x55\x12" + bytes(range(11)))
            self.assertEqual(bytes.fromhex(rows[-2]["payload_hex"])[0:3], b"\x01\x00\x01")
            control = struct.unpack("<fffIIIII", bytes.fromhex(rows[-1]["payload_hex"]))
            self.assertEqual(control, (90.5, 89.25, -3.5, 100, 2500, 1, 2, 1))


if __name__ == "__main__":
    unittest.main()
