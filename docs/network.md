# 跨网络部署

默认在线模式通过本机 TCP 传输。跨网络时，由发送端把双目帧和 IMU 发到 WSS 中继，各接收端独立运行 OpenVINS、显示 RViz。接收端需要 ROS 2 Humble、RViz 和编译好的适配器。 [开发环境配置](development.md)

## 中继

在具有 TLS 证书和公网入口的服务器上部署 `live_vio/relay.py`。为同一实验的发送端和接收端安全分发令牌文件。

```bash
python3 -m venv .venv
.venv/bin/pip install websockets==12.0
openssl rand -hex 32 > token.txt
.venv/bin/python live_vio/relay.py --host 0.0.0.0 --port 8443 \
  --cert /path/to/fullchain.pem --key /path/to/privkey.pem --token-file token.txt
```

## 发送端和接收端

每台机器在自己的 `live_vio/network_config.local.json` 中填写下列键。令牌和自定义 CA 的路径均使用 WSL 内的可读路径。

```json
{
  "mode": "relay",
  "relay_url": "wss://vio.example.org:8443",
  "token_file": "/path/to/token.txt",
  "stream": "demo"
}
```

使用私有 CA 时，可在同一文件加上 `ca_file`。各机器应检出同一提交，以便加载一致的场景快照和相机标定。先在各接收端从 WSL 启动，再在发送端运行 `start_demo.bat` 的在线模式。

```bash
bash live_vio/start_receiver.sh --run "$HOME/vio-runs/receiver-01" --receiver-only
```

在本地拓扑中，可直接从所有机器的 `network_config.local.json` 移除上述键，恢复默认的本机 TCP 模式。
