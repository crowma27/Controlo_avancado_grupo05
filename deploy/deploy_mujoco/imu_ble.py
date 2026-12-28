"""Recetor BLE e conversao de angulos relativos em velocidades do G1."""
import argparse
import asyncio
import math
import struct
import threading
import time

SERVICE = "14ac0500-17a0-4bfc-a341-424150050001"
CHAR = "14ac0500-17a0-4bfc-a341-424150050002"
# Mesmo formato de enviar() no ESP32. Os dois ângulos chegam em centésimos de grau.
FRAME = struct.Struct("<BBHIhh")
TIMEOUT = 0.30


def options(parser):
    parser.add_argument("--demo", action="store_true", help="gestos simulados sem placa")
    parser.add_argument("--address", help="endereco BLE da placa")
    parser.add_argument("--invert-pitch", action="store_true")
    parser.add_argument("--invert-yaw", action="store_true")


def axis(angle, dead, full, limit):
    # Até dead o pedido é zero. Cresce linearmente até full e mantém o sinal do gesto.
    return math.copysign(limit * min(1., max(0., (abs(angle)-dead)/(full-dead))), angle)


class Receiver:
    def __init__(self, args):
        self.args = args
        self.last = None
        self.lost = 0
        self.stop = threading.Event()

    def receive(self, sender, data):
        if len(data) != FRAME.size:
            self.last = None
            return
        version, flags, seq, ms, p, y = FRAME.unpack(data)
        if version != 1 or abs(y) > 18000 or abs(p) > 18000 or flags & 0xf0:
            self.last = None
            return
        now = time.monotonic()
        old = self.last
        if old is not None:
            # O contador volta a zero depois de 65535. Ignorar repetições e pacotes antigos.
            delta = (seq-old[1]) % 65536
            if delta == 0 or delta >= 32768:
                return
            self.lost += delta-1
        self.last = now, seq, ms, flags, p/100., y/100.

    def read(self):
        frame = self.last
        # Usar o relógio do PC para anular os pedidos após 300 ms sem dados válidos.
        if frame is None or time.monotonic()-frame[0] > TIMEOUT:
            return 0., 0., "SEM DADOS"
        _, seq, ms, flags, pitch, yaw = frame
        if not flags & 1:
            return 0., 0., "CALIBRAR"
        if self.args.invert_pitch:
            pitch = -pitch
        if self.args.invert_yaw:
            yaw = -yaw
        # Pitch controla o avanço em m/s. Yaw pede uma velocidade em rad/s enquanto a placa estiver rodada.
        vx = axis(pitch, 5, 30, .40)
        omega = axis(yaw, 8, 45, .60)
        # MAG ON indica permissão para corrigir. A aceitação desta amostra está no bit de valor 4.
        status = "DEMO" if self.args.demo else ("MAG ON" if flags & 2 else "MAG OFF")
        return vx, omega, f"{status} P {pitch:+.1f} Y {yaw:+.1f}"

    async def run(self):
        from bleak import BleakClient, BleakScanner
        while not self.stop.is_set():
            try:
                print("A procurar CA05-IMU...", flush=True)
                if self.args.address:
                    device = await BleakScanner.find_device_by_address(self.args.address, timeout=5)
                else:
                    device = await BleakScanner.find_device_by_filter(
                        lambda dev, adv: SERVICE in adv.service_uuids, timeout=5)
                if device is None:
                    continue
                async with BleakClient(device, timeout=10) as client:
                    # As notificações atualizam a última leitura sem bloquear a simulação.
                    await client.start_notify(CHAR, self.receive)
                    print("Ligado a", device.address, flush=True)
                    start = time.monotonic()
                    while client.is_connected and not self.stop.is_set():
                        stamp = self.last[0] if self.last else start
                        if time.monotonic()-stamp > 2:
                            break
                        await asyncio.sleep(.05)
                    self.last = None
            except Exception as exc:
                print("BLE:", exc, flush=True)
            finally:
                self.last = None
            await asyncio.sleep(1)

    def simulate(self):
        seq = 0
        start = time.monotonic()
        while not self.stop.is_set():
            ms = int(1000*(time.monotonic()-start))
            p, y = [(0,0),(30,0),(20,30),(0,-45),(-20,0),(0,0)][ms//2000 % 6]
            self.receive(None, FRAME.pack(1,1,seq%65536,ms%2**32,p*100,y*100))
            seq += 1
            self.stop.wait(.02)

    def __enter__(self):
        if not self.args.demo:
            try:
                import bleak
            except ImportError as exc:
                raise SystemExit("Instala com python -m pip install bleak==0.22.3") from exc
        target = self.simulate if self.args.demo else lambda: asyncio.run(self.run())
        self.thread = threading.Thread(target=target, daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.thread.join(timeout=2)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    options(parser)
    try:
        with Receiver(parser.parse_args()) as receiver:
            while True:
                vx, w, status = receiver.read()
                frame = receiver.last
                seq = frame[1] if frame else "-"
                print(f"{status:28s} vx {vx:+.2f} m/s  w {w:+.2f} rad/s  "
                      f"seq {seq}  lacunas {receiver.lost}", flush=True)
                time.sleep(.2)
    except KeyboardInterrupt:
        pass
