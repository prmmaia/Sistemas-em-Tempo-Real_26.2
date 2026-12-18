#!/usr/bin/env python3

import sys
import threading
import time
from datetime import datetime

import serial

NUM_ESTUFAS = 1
TAM_BUFFER = 64
PERIODO_SUPERVISOR = 0.100



def checksum(payload: str) -> str:
    cs = 0
    for ch in payload:
        cs ^= ord(ch)
    return f"{cs:02X}"


def validar_quadro(linha: str):
    """Retorna o payload, ou None se o checksum nao confere."""
    ini, ast = linha.find("$"), linha.rfind("*")
    if ini < 0 or ast < ini:
        return None
    payload = linha[ini + 1:ast]
    return payload if checksum(payload) == linha[ast + 1:].upper() else None


class BufferCircular:
    def __init__(self, capacidade: int):
        self.itens = [None] * capacidade
        self.cap = capacidade
        self.ini = self.fim = 0
        self.vazio = threading.Semaphore(capacidade)
        self.cheio = threading.Semaphore(0)
        self.lock = threading.Lock()

    def inserir(self, item):
        """Produtor: nao bloqueia; se estiver cheio, a mensagem e descartada."""
        if not self.vazio.acquire(blocking=False):
            return
        with self.lock:
            self.itens[self.fim] = item
            self.fim = (self.fim + 1) % self.cap
        self.cheio.release()

    def retirar(self):
        """Consumidor: retorna a mensagem ou None se estiver vazio."""
        if not self.cheio.acquire(blocking=False):
            return None
        with self.lock:
            item = self.itens[self.ini]
            self.ini = (self.ini + 1) % self.cap
        self.vazio.release()
        return item


class Supervisorio:
    def __init__(self, porta: str):
        self.ser = serial.Serial(porta, 115200, timeout=0.2)
        self.ser.reset_input_buffer()
        self.buffers = [BufferCircular(TAM_BUFFER) for _ in range(NUM_ESTUFAS)]
        self.parar = threading.Event()
        self.exibir = threading.Event()
        self.exibir.set()
        self.invalidas = 0

    def enviar(self, payload: str):

        self.ser.write(f"${payload}*{checksum(payload)}\n".encode())

    def thread_recepcao(self):
        while not self.parar.is_set():
            linha = self.ser.readline().decode("ascii", errors="ignore").strip()
            if not linha:
                continue
            payload = validar_quadro(linha)
            if payload is None:
                if "$" in linha:
                    self.invalidas += 1
                continue
            campos = payload.split(",")
            if campos[0] == "T" and len(campos) == 10 and campos[1].isdigit():
                z = int(campos[1])
                if 1 <= z <= NUM_ESTUFAS:
                    self.buffers[z - 1].inserir(campos)
            elif campos[0] == "K":
                print(f"ESP32 confirmou: {payload}")

    def thread_supervisor(self, i: int):
        ult_seq = None
        perdidas = 0
        prox = time.monotonic()
        while not self.parar.is_set():
            prox += PERIODO_SUPERVISOR
            time.sleep(max(0.0, prox - time.monotonic()))

            while (c := self.buffers[i].retirar()) is not None:
                _, z, seq, _t_ms, luz, sp, pwm, modo, alarmes, dl = c
                seq = int(seq)
                if ult_seq is not None and seq > ult_seq + 1:
                    perdidas += seq - ult_seq - 1
                ult_seq = seq
                if self.exibir.is_set():
                    hora = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                    status = "EMERGENCIA" if modo == "E" else "OK"
                    print(f"[{hora}] E{z} seq={seq:<6d} | luz={int(luz):4d} sp={int(sp):4d} pwm={int(pwm):4d}"
                          f" | modo={modo} alarmes=0x{alarmes} {status:<10s} | DL_esp={dl}"
                          f" | perdidas={perdidas} invalidas={self.invalidas}")

    def executar(self):
        threads = [threading.Thread(target=self.thread_recepcao, daemon=True)]
        threads += [threading.Thread(target=self.thread_supervisor, args=(i,), daemon=True)
                    for i in range(NUM_ESTUFAS)]
        for t in threads:
            t.start()

        print(f"=== Supervis├│rio E2 ({self.ser.port}) ===")
        print("Comandos: s <z> <sp> (setpoint 0..1000) | r (reset da emerg├¬ncia) | p (pausa a tela) | q (sair)\n")
        try:
            for linha in sys.stdin:
                tok = linha.split()
                if tok == ["q"]:
                    break
                elif tok == ["p"]:
                    if self.exibir.is_set():
                        self.exibir.clear()
                        print("--- exibicao pausada ---")
                    else:
                        self.exibir.set()
                        print("--- exibicao retomada ---")
                elif tok == ["r"]:
                    self.enviar("R")
                elif (len(tok) == 3 and tok[0] == "s" and tok[1].isdigit() and tok[2].isdigit()
                      and 1 <= int(tok[1]) <= NUM_ESTUFAS and int(tok[2]) <= 1000):
                    self.enviar(f"S,{int(tok[1])},{int(tok[2])}")
                elif tok:
                    print("[AVISO] Use: s <z> <sp> | r | p | q   (ex.: s 1 600)")
        except KeyboardInterrupt:
            pass
        self.parar.set()
        for t in threads:
            t.join(timeout=1.0)
        self.ser.close()
        print("Supervisorio encerrado.")


if __name__ == "__main__":
    Supervisorio(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0").executar()
