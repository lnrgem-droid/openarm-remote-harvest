import json
import struct
import yaml
from rc_chassis_control.rc_calibrate import crc16
from rc_chassis_control.rc_normalize import build_maps


class Input:
    def __init__(self, share):
        config = yaml.safe_load((share/'config/params.yaml').read_text(encoding='utf8'))
        self.p = p = config['rc_chassis_control']['ros__parameters']
        self.lift = config['rc_can1_control']['ros__parameters']
        self.t, self.s = p['throttle_channel'], p['steering_channel']
        doc = json.loads((share/'config/calibration.json').read_text(encoding='utf8'))
        self.maps, _ = build_maps(doc, 20., p['throttle_deadzone'], p['steering_deadzone'],
                                  p['switch_tolerance'], throttle_channel=self.t, steering_channel=self.s)
        if len({self.t, self.s, 5, 7, 8}) != 5:
            raise ValueError('通道冲突')
        for ch in (self.t, self.s, 5, 7, 8):
            if ch not in self.maps:
                raise ValueError(f'CH{ch} 缺少校准')

    def packet(self, mode, key=''):
        data = [1024]*16
        def put(ch, label):
            data[ch-1] = round(self.maps[ch].points[label])
        for ch in (self.t, self.s):
            put(ch, 'rest')
        put(5, {'驻车':'upper','行驶':'middle','横移':'lower','升降':'upper'}[mode])
        put(8, 'upper')
        put(7, 'middle')
        if key:
            if mode == '升降' and key in ('上升','下降'):
                put(7, 'upper' if key == '上升' else 'lower')
            elif mode in ('行驶','横移') and key in ('前进','后退','向左','向右'):
                ch = self.t if key in ('前进','后退') else self.s
                rest = data[ch-1]
                put(ch, 'positive' if key in ('前进','向左') else 'negative')
                data[ch-1] = round((rest + data[ch-1])/2)
            else:
                raise ValueError('无效操作')
        body = struct.pack('>2s16HB', b'\x55\xaa', *data, 0)
        return body + struct.pack('<HB', crc16(body), 0)
