using System;
using System.IO.Ports;
using System.Threading;

namespace ArmTrajectory
{
    /// <summary>串口接收：独立线程阻塞读，收到多少交多少，绝不丢帧。</summary>
    public sealed class SerialLink : IDisposable
    {
        private SerialPort _port;
        private Thread _thread;
        private volatile bool _running;
        private readonly byte[] _buffer = new byte[8192];

        public Action<byte[], int> Data;
        public string LastError = string.Empty;
        public long Bytes;

        public bool IsOpen
        {
            get { return _port != null && _port.IsOpen; }
        }

        public string PortName
        {
            get { return _port == null ? string.Empty : _port.PortName; }
        }

        public int BaudRate
        {
            get { return _port == null ? 0 : _port.BaudRate; }
        }

        public void Open(string portName, int baudRate)
        {
            Close();
            SerialPort port = new SerialPort(portName, baudRate, Parity.None, 8, StopBits.One);
            port.Handshake = Handshake.None;
            port.ReadBufferSize = 1 << 16;
            port.WriteBufferSize = 4096;
            port.ReadTimeout = 50;
            port.DtrEnable = true;
            port.RtsEnable = true;
            port.Open();
            port.DiscardInBuffer();
            _port = port;
            _running = true;
            _thread = new Thread(RxLoop);
            _thread.IsBackground = true;
            _thread.Name = "serial-rx";
            _thread.Start();
        }

        private void RxLoop()
        {
            while (_running)
            {
                SerialPort port = _port;
                if (port == null) break;
                try
                {
                    int read = port.Read(_buffer, 0, _buffer.Length);
                    if (read > 0)
                    {
                        Bytes += read;
                        Action<byte[], int> handler = Data;
                        if (handler != null) handler(_buffer, read);
                    }
                }
                catch (TimeoutException)
                {
                }
                catch (Exception ex)
                {
                    LastError = ex.Message;
                    _running = false;
                    break;
                }
            }
        }

        public void Close()
        {
            _running = false;
            SerialPort port = _port;
            _port = null;
            if (port != null)
            {
                try { port.Close(); } catch { }
                try { port.Dispose(); } catch { }
            }
            Thread thread = _thread;
            _thread = null;
            if (thread != null)
            {
                try { thread.Join(400); } catch { }
            }
        }

        public void Dispose()
        {
            Close();
        }
    }
}
