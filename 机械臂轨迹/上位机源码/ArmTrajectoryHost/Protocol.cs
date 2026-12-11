using System;
using System.Diagnostics;
using System.Globalization;
using System.Text;

namespace ArmTrajectory
{
    /// <summary>一帧关节反馈解出来的结果。Joints[0..4] 左臂，Joints[5..9] 右臂，单位度。</summary>
    public sealed class JointSample
    {
        public double TMs;
        public uint Seq;
        public int Mask;
        public readonly float[] Joints = new float[10];

        public bool HasLeft { get { return (Mask & 1) != 0; } }
        public bool HasRight { get { return (Mask & 2) != 0; } }
    }

    /// <summary>CRC-16/CCITT-FALSE：初值 0xFFFF，多项式 0x1021，不反射，不异或输出。</summary>
    public static class Crc16
    {
        public static ushort Compute(byte[] data, int offset, int length)
        {
            ushort crc = 0xFFFF;
            for (int i = 0; i < length; i++)
            {
                crc ^= (ushort)(data[offset + i] << 8);
                for (int bit = 0; bit < 8; bit++)
                {
                    if ((crc & 0x8000) != 0)
                    {
                        crc = (ushort)((crc << 1) ^ 0x1021);
                    }
                    else
                    {
                        crc = (ushort)(crc << 1);
                    }
                }
            }
            return crc;
        }
    }

    /// <summary>
    /// 串口帧解析器：同时兼容两条链路格式，自动识别，不需要用户切换。
    /// 1) 二进制：AA 55 | 版本01 | 类型01 | 序号(2,小端) | 长度(1) | 载荷 | CRC16(2,小端)
    ///    载荷 = 臂掩码(1) + 每条存在的臂 5 x int16(小端，0.01 度)
    /// 2) 文本：$J,序号,左臂5个,右臂5个\n   （浮点，单位度；也可只发 5 个表示左臂）
    /// </summary>
    public sealed class FrameParser
    {
        public const byte Header0 = 0xAA;
        public const byte Header1 = 0x55;
        public const byte Version = 0x01;
        public const byte TypeJoints = 0x01;

        private readonly byte[] _buffer = new byte[16384];
        private int _length;
        private readonly Stopwatch _clock;

        public long Frames;
        public long CrcErrors;
        public long FormatErrors;
        public long TextLines;
        public long BytesDropped;

        public Action<JointSample> OnSample;

        public FrameParser(Stopwatch clock)
        {
            _clock = clock;
        }

        public void Feed(byte[] data, int count)
        {
            if (data == null || count <= 0) return;
            if (count > _buffer.Length)
            {
                int skip = count - _buffer.Length;
                Buffer.BlockCopy(data, skip, _buffer, 0, _buffer.Length);
                _length = _buffer.Length;
                Parse();
                return;
            }
            if (_length + count > _buffer.Length)
            {
                BytesDropped += _length;
                _length = 0;
            }
            Buffer.BlockCopy(data, 0, _buffer, _length, count);
            _length += count;
            Parse();
        }

        private void Parse()
        {
            int i = 0;
            while (i < _length)
            {
                byte b = _buffer[i];
                if (b == Header0)
                {
                    if (i + 1 >= _length) break;
                    if (_buffer[i + 1] != Header1) { i++; continue; }
                    int available = _length - i;
                    if (available < 9) break;
                    if (_buffer[i + 2] != Version || _buffer[i + 3] != TypeJoints)
                    {
                        FormatErrors++;
                        i++;
                        continue;
                    }
                    int payloadLength = _buffer[i + 6];
                    int arms = CountArms(_buffer[i + 7]);
                    if (arms <= 0 || payloadLength != 1 + 10 * arms)
                    {
                        FormatErrors++;
                        i++;
                        continue;
                    }
                    int total = 9 + payloadLength;
                    if (available < total) break;
                    ushort expected = (ushort)(_buffer[i + 7 + payloadLength] | (_buffer[i + 8 + payloadLength] << 8));
                    ushort actual = Crc16.Compute(_buffer, i + 2, 5 + payloadLength);
                    if (expected != actual)
                    {
                        CrcErrors++;
                        i++;
                        continue;
                    }
                    int seq = _buffer[i + 4] | (_buffer[i + 5] << 8);
                    JointSample sample = DecodeBinary(i + 7, payloadLength, seq);
                    if (sample != null && OnSample != null) OnSample(sample);
                    Frames++;
                    i += total;
                    continue;
                }

                if (b == (byte)'$')
                {
                    int newline = -1;
                    for (int k = i; k < _length; k++)
                    {
                        if (_buffer[k] == (byte)'\n') { newline = k; break; }
                    }
                    if (newline < 0)
                    {
                        if (_length - i > 512) { BytesDropped += _length - i; i = _length; }
                        break;
                    }
                    ParseTextLine(i, newline);
                    i = newline + 1;
                    continue;
                }

                i++;
            }

            if (i > 0)
            {
                int remain = _length - i;
                if (remain > 0) Buffer.BlockCopy(_buffer, i, _buffer, 0, remain);
                _length = remain;
            }
        }

        private static int CountArms(byte mask)
        {
            int arms = 0;
            if ((mask & 1) != 0) arms++;
            if ((mask & 2) != 0) arms++;
            return arms;
        }

        private JointSample DecodeBinary(int offset, int payloadLength, int seq)
        {
            byte mask = _buffer[offset];
            int p = offset + 1;
            JointSample s = new JointSample();
            s.Seq = (uint)seq;
            s.Mask = mask & 3;
            s.TMs = _clock.Elapsed.TotalMilliseconds;
            for (int arm = 0; arm < 2; arm++)
            {
                bool present = (mask & (1 << arm)) != 0;
                for (int joint = 0; joint < 5; joint++)
                {
                    int index = arm * 5 + joint;
                    if (present)
                    {
                        short raw = (short)(_buffer[p] | (_buffer[p + 1] << 8));
                        p += 2;
                        s.Joints[index] = raw / 100.0f;
                    }
                    else
                    {
                        s.Joints[index] = float.NaN;
                    }
                }
            }
            return s;
        }

        private void ParseTextLine(int start, int end)
        {
            while (end > start && (_buffer[end - 1] == (byte)'\r' || _buffer[end - 1] == (byte)' ')) end--;
            int i = start;
            while (i < end && (_buffer[i] == (byte)' ' || _buffer[i] == (byte)'\t')) i++;
            if (end - i < 8) return;
            byte j1 = _buffer[i + 1];
            if (j1 != (byte)'J' && j1 != (byte)'j') return;
            byte j2 = _buffer[i + 2];
            if (j2 != (byte)',' && j2 != (byte)':') return;

            string line = Encoding.ASCII.GetString(_buffer, i, end - i);
            string[] parts = line.Substring(3).Split(new char[] { ',', ';' }, StringSplitOptions.RemoveEmptyEntries);
            if (parts.Length < 6) { FormatErrors++; return; }
            uint seq;
            if (!uint.TryParse(parts[0].Trim(), NumberStyles.Integer, CultureInfo.InvariantCulture, out seq))
            {
                FormatErrors++;
                return;
            }
            int values = parts.Length - 1;
            if (values != 5 && values != 10) { FormatErrors++; return; }

            float[] parsed = new float[values];
            for (int k = 0; k < values; k++)
            {
                if (!float.TryParse(parts[1 + k].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out parsed[k]))
                {
                    FormatErrors++;
                    return;
                }
            }

            JointSample s = new JointSample();
            s.Seq = seq;
            s.TMs = _clock.Elapsed.TotalMilliseconds;
            s.Mask = values >= 10 ? 3 : 1;
            for (int k = 0; k < 10; k++) s.Joints[k] = float.NaN;
            for (int k = 0; k < values; k++) s.Joints[k] = parsed[k];
            TextLines++;
            Frames++;
            if (OnSample != null) OnSample(s);
        }
    }
}
