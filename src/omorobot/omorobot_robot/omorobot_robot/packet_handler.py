import time
import serial
from rclpy.logging import get_logger


class PacketHandler:
    """
    r1d2_v1.30 펌웨어 전용 PacketHandler — 폴링 방식
    MCU 응답: #ENCOD,L,R  #ODO,L,R  #DIFFV,L,R  #BAT,v1,v2,v3
    패킷 구분자: \r 또는 \r\n (혼용)
    """

    def __init__(self, port: str, baudrate: int):
        self.ser = serial.Serial()
        self.ser.port     = port
        self.ser.baudrate = baudrate
        self.ser.timeout  = 0.05
        try:
            self.ser.open()
        except serial.SerialException as e:
            raise RuntimeError(f'Failed to open serial port {port}: {e}')

        if not self.ser.is_open:
            raise RuntimeError('Serial port open error')

        self.ser.reset_input_buffer()
        self.ser.reset_output_buffer()

        # 상태 변수
        self._enc          = [0, 0]
        self._odo          = [0.0, 0.0]
        self._diffv        = [0.0, 0.0]
        self._bat          = [0.0, 0.0, 0.0]
        self._enc_received = False

        # 수신 버퍼 (패킷 재조립용)
        self._buf = b''

        self.print('PacketHandler ready — polling mode (r1d2_v1.30)')

    def print(self, msg: str):
        get_logger('packet_handler').info(msg)

    # ──────────────────────────────────────────────────────────────────
    # 송신
    # ──────────────────────────────────────────────────────────────────
    def _write(self, cmd: str):
        if not self.ser.is_open:
            return
        try:
            self.ser.write((cmd + '\r\n').encode())
        except serial.SerialException as e:
            self.print(f'Serial write error: {e}')

    # ──────────────────────────────────────────────────────────────────
    # 쿼리
    # ──────────────────────────────────────────────────────────────────
    def query_encod(self):
        self._write('$QENCOD')

    def query_odo(self):
        self._write('$QODO')

    def query_diffv(self):
        self._write('$QDIFFV')

    def query_bat(self):
        self._write('$QBAT')

    def odo_reset(self):
        self._write('$SODO')

    # ──────────────────────────────────────────────────────────────────
    # 속도 명령
    # ──────────────────────────────────────────────────────────────────
    def vw_command(self, lin_vel_mms: float, ang_vel_mrads: float):
        """lin_vel_mms [mm/s], ang_vel_mrads [mrad/s]"""
        self._write(f'$CVW,{int(round(lin_vel_mms))},{int(round(ang_vel_mrads))}')

    # ──────────────────────────────────────────────────────────────────
    # 수신 파싱
    # ──────────────────────────────────────────────────────────────────
    def read_packet(self):
        """
        시리얼 버퍼를 읽어 \r 또는 \n 단위로 잘라 파싱한다.
        여러 패킷이 한 번에 와도 모두 처리한다.
        """
        try:
            if self.ser.in_waiting <= 0:
                return

            # 버퍼에 추가
            self._buf += self.ser.read(self.ser.in_waiting)

            # \r 과 \n 을 모두 구분자로 사용해 토큰화
            # replace \r\n → \n, \r → \n 후 split
            normalized = self._buf.replace(b'\r\n', b'\n').replace(b'\r', b'\n')

            # 마지막 \n 이후의 미완성 데이터는 버퍼에 보존
            parts = normalized.split(b'\n')
            self._buf = parts[-1]   # 마지막 조각 (미완성일 수 있음)

            for part in parts[:-1]:
                text = part.decode('utf-8', 'ignore').strip()
                if text:
                    self._parse_line(text)

        except Exception as e:
            self.print(f'read_packet error: {e}')
            self._buf = b''   # 버퍼 초기화

    def _parse_line(self, text: str):
        """
        '#HEADER,v1,v2,...' 형식의 한 줄을 파싱한다.
        한 줄 안에 '#'이 여러 개인 경우(패킷 붙음)도 처리한다.
        """
        try:
            # '#' 기준으로 분리해 각 토큰을 독립 패킷으로 처리
            tokens = text.split('#')
            for token in tokens:
                token = token.strip()
                if not token:
                    continue
                if 'ERR' in token:
                    continue

                parts  = token.split(',')
                header = parts[0]

                if header == 'ENCOD' and len(parts) >= 3:
                    self._enc = [int(parts[1]), int(parts[2])]
                    self._enc_received = True

                elif header == 'ODO' and len(parts) >= 3:
                    self._odo = [float(parts[1]), float(parts[2])]

                elif header == 'DIFFV' and len(parts) >= 3:
                    self._diffv = [float(parts[1]), float(parts[2])]

                elif header == 'BAT' and len(parts) >= 4:
                    self._bat = [float(parts[1]), float(parts[2]), float(parts[3])]

                elif header == 'PEEN':
                    pass   # $cPEEN 응답 — 무시

        except Exception as e:
            self.print(f'_parse_line error: {e}  text={text!r}')

    # ──────────────────────────────────────────────────────────────────
    # 종료
    # ──────────────────────────────────────────────────────────────────
    def close_port(self):
        try:
            self.vw_command(0, 0)
            time.sleep(0.1)
        except Exception:
            pass
        finally:
            if self.ser.is_open:
                self.ser.close()
                self.print('Serial port closed')
