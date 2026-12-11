using System;
using System.Collections.Concurrent;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Threading;

namespace ArmTrajectory
{
    /// <summary>
    /// 单条臂的轨迹日志：后台线程写盘，采集线程只做一次入队，200 Hz 也不会卡住串口。
    /// 文件为 UTF-8 无 BOM、LF 换行。
    /// </summary>
    public sealed class ArmRecorder : IDisposable
    {
        private readonly BlockingCollection<string> _queue =
            new BlockingCollection<string>(new ConcurrentQueue<string>(), 200000);
        private readonly Thread _thread;
        private readonly StreamWriter _writer;
        private readonly Stopwatch _elapsed = Stopwatch.StartNew();
        private readonly string _armName;
        private long _points;
        private volatile bool _closed;
        private string _footer = string.Empty;

        public string FilePath { get; private set; }

        public string ArmName
        {
            get { return _armName; }
        }

        public long Points
        {
            get { return Interlocked.Read(ref _points); }
        }

        public double Seconds
        {
            get { return _elapsed.Elapsed.TotalSeconds; }
        }

        private ArmRecorder(string path, string armName, string header)
        {
            FilePath = path;
            _armName = armName;
            FileStream stream = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.Read, 1 << 16);
            _writer = new StreamWriter(stream, new UTF8Encoding(false));
            _writer.NewLine = "\n";
            _writer.Write(header);
            _writer.Flush();
            _thread = new Thread(WriterLoop);
            _thread.IsBackground = true;
            _thread.Name = "traj-writer";
            _thread.Start();
        }

        public static ArmRecorder Start(string directory, string armName, string source, bool demo)
        {
            Directory.CreateDirectory(directory);
            string stamp = DateTime.Now.ToString("yyyyMMdd_HHmmss", CultureInfo.InvariantCulture);
            string baseName = armName + "轨迹_" + stamp;
            string path = Path.Combine(directory, baseName + ".txt");
            int suffix = 2;
            while (File.Exists(path))
            {
                path = Path.Combine(directory, baseName + "_" + suffix.ToString(CultureInfo.InvariantCulture) + ".txt");
                suffix++;
            }

            StringBuilder header = new StringBuilder();
            header.Append("# 机械臂电机轨迹日志\n");
            header.Append("# 名称: ").Append(armName).Append('\n');
            header.Append("# 工程: 2027ROBOCON / First_Project / BR\n");
            header.Append("# 开始时间: ").Append(DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff", CultureInfo.InvariantCulture)).Append('\n');
            header.Append("# 数据来源: ").Append(source).Append('\n');
            if (demo) header.Append("# 备注: 演示模式（上位机内部生成，非实机数据）\n");
            header.Append("# 关节顺序: 根部(root) / 肩部(shoulder) / 肘部(elbow) / 腕部(wrist) / 旋转(rotation)\n");
            header.Append("# 角度单位: deg（度），保留 3 位小数\n");
            header.Append("# t_ms: 上位机收到该帧时的单调时钟，单位毫秒\n");
            header.Append("# Seq: MCU 帧序号，每发一帧加 1，可用来查丢帧\n");
            header.Append("# 列: t_ms Seq 根部 肩部 肘部 腕部 旋转\n");
            header.Append("# ------------------------------------------------------------\n");
            return new ArmRecorder(path, armName, header.ToString());
        }

        public void Add(JointSample sample, int offset)
        {
            if (_closed) return;
            StringBuilder line = new StringBuilder(96);
            line.Append(sample.TMs.ToString("F1", CultureInfo.InvariantCulture));
            line.Append(' ');
            line.Append(sample.Seq.ToString(CultureInfo.InvariantCulture));
            for (int joint = 0; joint < 5; joint++)
            {
                line.Append(' ');
                line.Append(sample.Joints[offset + joint].ToString("F3", CultureInfo.InvariantCulture));
            }
            try
            {
                if (_queue.TryAdd(line.ToString(), 250))
                {
                    Interlocked.Increment(ref _points);
                }
            }
            catch (InvalidOperationException)
            {
            }
        }

        private void WriterLoop()
        {
            try
            {
                foreach (string line in _queue.GetConsumingEnumerable())
                {
                    _writer.Write(line);
                    _writer.Write('\n');
                }
            }
            catch (Exception)
            {
            }

            try
            {
                _writer.Write(_footer);
                _writer.Flush();
                _writer.Close();
                _writer.Dispose();
            }
            catch (Exception)
            {
            }
        }

        public void Stop()
        {
            if (_closed) return;
            _closed = true;
            double seconds = _elapsed.Elapsed.TotalSeconds;
            long points = Points;
            double rate = seconds > 0.001 ? points / seconds : 0;
            StringBuilder footer = new StringBuilder();
            footer.Append("# ------------------------------------------------------------\n");
            footer.Append("# 结束时间: ").Append(DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss.fff", CultureInfo.InvariantCulture)).Append('\n');
            footer.Append("# 记录点数: ").Append(points.ToString(CultureInfo.InvariantCulture)).Append('\n');
            footer.Append("# 记录时长: ").Append(seconds.ToString("F3", CultureInfo.InvariantCulture)).Append(" s\n");
            footer.Append("# 平均频率: ").Append(rate.ToString("F2", CultureInfo.InvariantCulture)).Append(" Hz\n");
            _footer = footer.ToString();
            try { _queue.CompleteAdding(); } catch (Exception) { }
            try { _thread.Join(4000); } catch (Exception) { }
        }

        public void Dispose()
        {
            Stop();
        }
    }
}
