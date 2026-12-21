"""Prepare a NEW ROS source copy from the reviewed overlay. Does not build, deploy or start."""
import hashlib
import shutil
import sys
from pathlib import Path

KNOWN={
    'follower.py':'547b24bb82951c430d279123cf18d1adc4cda1c771251a3755514d70176783a9',
    'follower_jog.py':'e663935a6c338811571b556a1566f1ff22c6ee248d6b120b6b754114ca6f3431',
    'site_config.py':'ff11b8a640c0b6db95811aa7f4a0a0472c549ffba3ac829538c95ac9f4c43664',
    'geometry.py':'fafac3002140b361ee06308bbcc02cdb2e1efe33d37933ae59ae724b956db814',
}


def stage(src,dest):
    src=src.resolve(strict=True)
    dest=dest.resolve()
    name='remote_teleop_runtime'
    pkg=src/name
    if dest.exists() or src in dest.parents:
        raise ValueError('输出必须是源包之外的新目录')
    for file,digest in KNOWN.items():
        if hashlib.sha256((pkg/file).read_bytes()).hexdigest()!=digest:
            raise ValueError('跟随器文件与审核版本不一致，请复核：'+file)
    if any(p.is_symlink() for p in src.rglob('*')):
        raise ValueError('源目录含符号链接，无法隔离复制')
    text=(pkg/'follower.py').read_text()
    old='from .follower_jog import JogAuthority'
    if text.count(old)!=1:
        raise ValueError('跟随器入口不匹配')
    text=text.replace(old,'from .return95 import ReturnAuthority as JogAuthority')
    module=Path(__file__).with_name('return95.py')
    geometry=module.parent.parent/'geometry.py'
    config=geometry.with_name('site_config.py')
    updated={}
    for file, digest in [
            (geometry,'8bc9f321d930304bd863b4cc08785b781998ba46d941d0f08d23515a673a1041'),
            (module,'a92f0dc2b9e3784e3b4299633518ac0a53d174584183b6f0f1e5f387ea6373e5'),
            (config,'816f8f93fd29d7bac90acc8d745d85fc8f618c3cac07613d9c7bc9253697e1f7')]:
        data=file.read_bytes()
        if hashlib.sha256(data).hexdigest()!=digest:
            raise ValueError('回位源码需重新复核 '+file.name)
        if file == config:
            data=data.replace(b'from geometry import ',b'from .geometry import ',1)
        compile(data,file.name,'exec')
        updated[file.name]=data
    compile(text,'follower.py','exec')
    dest.mkdir(mode=0o700)
    copy=dest/'src'/name
    shutil.copytree(src,copy,ignore=shutil.ignore_patterns('__pycache__','*.pyc','.git'))
    for file, data in updated.items():
        (copy/name/file).write_bytes(data)
    (copy/name/'follower.py').write_text(text)
    print('已生成独立 ROS 源码副本，未编译或启动',copy)


if __name__=='__main__':
    if len(sys.argv)!=3:sys.exit('stage95.py 现有已审核ROS包源码目录 新建目录')
    stage(Path(sys.argv[1]),Path(sys.argv[2]))
