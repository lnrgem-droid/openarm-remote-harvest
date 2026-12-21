"""Copy CAN0 nominal bitrate to CAN1 (Linux, requires root for --apply)."""
import argparse
import json
import subprocess


def configuration(source='can0', target='can1'):
    if source == target:
        raise ValueError('Source and target must differ')
    result = subprocess.run(['ip', '-details', '-json', 'link', 'show', 'dev', source],
                            check=True, capture_output=True, text=True)
    info = json.loads(result.stdout)[0]['linkinfo']
    if info['info_kind'] != 'can':
        raise ValueError('Source must be a SocketCAN interface')
    settings = info['info_data']
    bitrate = settings.get('bittiming', {}).get('bitrate')
    if not isinstance(bitrate, int) or bitrate <= 0:
        raise ValueError('CAN0 has no configured nominal bitrate')
    return [
        ['ip', 'link', 'set', 'dev', target, 'down'],
        ['ip', 'link', 'set', 'dev', target, 'type', 'can', 'bitrate', str(bitrate),
         'restart-ms', str(settings.get('restart_ms', 0)), 'fd', 'off',
         'listen-only', 'off', 'loopback', 'off'],
        ['ip', 'link', 'set', 'dev', target, 'up'],
    ]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', default='can0')
    parser.add_argument('--target', default='can1')
    parser.add_argument('--apply', action='store_true', help='Apply; stop CAN1 controllers first')
    args = parser.parse_args()
    for command in configuration(args.source, args.target):
        print(' '.join(command), flush=True)
        if args.apply:
            subprocess.run(command, check=True)


if __name__ == '__main__':
    main()
