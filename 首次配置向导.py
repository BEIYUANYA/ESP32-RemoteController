# -*- coding: utf-8 -*-
"""ESP32-S3 遥控器 · 首次配置向导

交互式填写 will_SD/config 下的配置，避免新用户漏填导致功能不可用：
  wifi/wifi.cfg       WiFi 热点表
  mail/mail.cfg       邮件 SMTP
  mqtt/mqtt.cfg       MQTT Broker
  mqtt/pushme.cfg     PushMe 推送

用法：
  python 首次配置向导.py
  或直接双击 首次配置向导.bat
"""

import sys
import getpass
from pathlib import Path

# 打包成 exe 后 __file__ 指向临时解包目录，改用 exe 所在目录
if getattr(sys, 'frozen', False):
    ROOT = Path(sys.executable).resolve().parent
else:
    ROOT = Path(__file__).resolve().parent
CFG_DIR = ROOT / 'will_SD' / 'config'
if not CFG_DIR.is_dir():
    CFG_DIR = ROOT / 'config'

WIFI_FILE = CFG_DIR / 'wifi' / 'wifi.cfg'
MAIL_FILE = CFG_DIR / 'mail' / 'mail.cfg'
MQTT_FILE = CFG_DIR / 'mqtt' / 'mqtt.cfg'
PUSH_FILE = CFG_DIR / 'mqtt' / 'pushme.cfg'

# 模板里的占位符，出现即视为“还没填”
PLACEHOLDERS = (
    'your_password',
    'your_account@qq.com',
    'your_smtp_auth_code',
    'YOUR_PUSHME_KEY',
    'esp32_remote_demo',
)


def ask(prompt, default=''):
    tip = prompt
    if default:
        tip += '（默认：%s）' % default
    tip += ': '
    try:
        val = input(tip)
    except (EOFError, KeyboardInterrupt):
        print()
        raise SystemExit('\n已取消')
    val = val.strip()
    return val if val else default


def ask_yes(prompt, default=True):
    tip = '%s (%s)' % (prompt, 'Y/n' if default else 'y/N')
    val = ask(tip, '')
    if not val:
        return default
    return val.lower() in ('y', 'yes', '是', '1')


def ask_secret(prompt):
    # 非交互环境（管道/重定向）下 getpass 读不到输入，退回普通 input
    if not sys.stdin.isatty():
        return ask(prompt)
    try:
        val = getpass.getpass(prompt + ': ')
    except Exception:
        val = input(prompt + ': ')
    return val.strip()


def read_text(path):
    if not path.exists():
        return ''
    return path.read_text(encoding='utf-8', errors='ignore')


def write_lines(path, lines, header=None):
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        path.with_suffix(path.suffix + '.bak').write_text(
            read_text(path), encoding='utf-8')
    text = ''
    if header:
        text += header + '\n'
    text += '\n'.join(lines) + '\n'
    with open(path, 'w', encoding='utf-8', newline='\r\n') as f:
        f.write(text)
    try:
        shown = path.relative_to(ROOT)
    except ValueError:
        shown = path
    print('  已写入 %s' % shown)


def setup_wifi():
    print('\n== 1/4 WiFi 热点 ==')
    print('固件开机后按这里的顺序尝试连接（格式：SSID<TAB>密码）。')

    existing = []
    for line in read_text(WIFI_FILE).splitlines():
        line = line.strip()
        if not line or line.startswith('#'):
            continue
        parts = line.split('\t')
        if len(parts) == 2 and parts[0] and parts[1] not in PLACEHOLDERS:
            existing.append(parts)

    entries = []
    if existing:
        print('  现有热点：%s' % '、'.join(s for s, _ in existing))
        if ask_yes('  保留现有热点？', True):
            entries = existing

    while True:
        ssid = ask('  热点名称 SSID（直接回车结束添加）')
        if not ssid:
            break
        pwd = ask('  密码（开放网络直接回车）')
        entries.append([ssid, pwd])

    if not entries:
        print('  未填写热点，保持原文件不变')
        return

    write_lines(
        WIFI_FILE,
        ['%s\t%s' % (s, p) for s, p in entries],
        header='# WiFi 热点表（SSID<TAB>密码，一行一个，最多 16）',
    )


def setup_mail():
    print('\n== 2/4 邮件通知（SMTP）==')
    if not ask_yes('  是否配置邮件通知？', False):
        return

    host = ask('  SMTP 服务器', 'smtp.qq.com')
    port = ask('  SMTP 端口（SSL 用 465，STARTTLS 用 587）', '465')
    user = ask('  发件邮箱（登录账号）')
    pwd = ask_secret('  邮箱授权码（不是登录密码）')
    frm = ask('  发件人', user)
    to = ask('  收件人（多个用逗号分隔）', user)
    subject = ask('  邮件主题前缀', '[ESP32遥控器]')
    send_boot = '1' if ask_yes('  开机联网后自动发一条状态邮件？', False) else '0'

    if not user or not pwd:
        print('  警告：账号或授权码为空，邮件功能可能无法使用')

    write_lines(
        MAIL_FILE,
        [
            'enabled=1',
            'smtp_host=%s' % host,
            'smtp_port=%s' % port,
            'smtp_user=%s' % user,
            'smtp_pass=%s' % pwd,
            'from=%s' % frm,
            'to=%s' % to,
            'subject=%s' % subject,
            'send_on_boot=%s' % send_boot,
        ],
        header='# 邮件设置（SMTP）',
    )


def setup_mqtt():
    print('\n== 3/4 MQTT Broker ==')
    if not ask_yes('  是否配置 MQTT？', False):
        return

    name = ask('  连接名称', 'my_mqtt')
    host = ask('  服务器地址', 'broker.emqx.io')
    port = ask('  端口', '1883')
    cid = ask('  client_id', 'esp32_remote_01')
    user = ask('  用户名（无则回车）')
    pwd = ask_secret('  密码（无则回车）')
    pub = ask('  发布主题', 'esp32remote/%s/state' % cid)
    sub = ask('  订阅主题', 'esp32remote/%s/cmd' % cid)

    row = [name, 'tcp', host, port, cid, user, pwd, pub, sub, '0', '1', '120', '1']
    write_lines(
        MQTT_FILE,
        ['\t'.join(row)],
        header='# MQTT Broker 列表（网页配置生成）',
    )


def setup_pushme():
    print('\n== 4/4 PushMe 手机推送 ==')
    if not ask_yes('  是否配置 PushMe 推送？', False):
        return

    key = ask('  push_key（PushMe App 里获取）')
    if not key:
        print('  未填写 key，跳过')
        return
    server = ask('  服务器地址', 'https://push.i-i.me')
    title = ask('  推送标题', 'ESP32遥控器')

    write_lines(
        PUSH_FILE,
        [
            'push_key=%s' % key,
            'server=%s' % server,
            'title=%s' % title,
            'content=',
            'type=text',
        ],
    )


def report():
    print('\n== 检查结果 ==')
    missing = []
    for path in (WIFI_FILE, MAIL_FILE, MQTT_FILE, PUSH_FILE):
        text = read_text(path)
        for ph in PLACEHOLDERS:
            if ph in text:
                missing.append(path)
                break

    if missing:
        print('  以下文件仍含占位内容，对应功能需要时请再跑一次本工具：')
        for path in missing:
            try:
                shown = path.relative_to(ROOT)
            except ValueError:
                shown = path
            print('   - %s' % shown)
    else:
        print('  四个配置文件都已填写完整')


def main():
    print('=' * 46)
    print(' ESP32-S3 遥控器 · 首次配置向导')
    print('=' * 46)

    if not CFG_DIR.is_dir():
        print('找不到配置目录：%s' % CFG_DIR)
        print('请把本程序与 will_SD 目录放在同一层，或直接在 SD 卡根目录运行。')
        return 1

    print('配置目录：%s' % CFG_DIR)

    setup_wifi()
    setup_mail()
    setup_mqtt()
    setup_pushme()
    report()

    print('\n完成后把 will_SD 里的内容拷贝到 SD 卡根目录即可。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
