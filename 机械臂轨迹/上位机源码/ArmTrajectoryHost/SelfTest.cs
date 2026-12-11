using System;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Runtime.InteropServices;
using System.Text;

namespace ArmTrajectory
{
    public static class SelfTest
    {
        private static int _failed;
        private static readonly StringBuilder Report = new StringBuilder();
        private static readonly Stopwatch Clock = Stopwatch.StartNew();

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool AttachConsole(int processId);

        [DllImport("kernel32.dll", SetLastError = true)]
        private static extern bool AllocConsole();

        public static int Run()
        {
            try
            {
                if (!AttachConsole(-1)) AllocConsole();
            }
            catch (Exception)
            {
            }

            Report.AppendLine("机械臂电机轨迹规划 - 自检");
            Report.AppendLine("时间: " + DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture));

            TestCrc();
            TestBinaryFrame();
            TestTextLine();
            TestCorruption();
            TestRecorder();

            Report.AppendLine(_failed == 0 ? "结果: 全部通过" : "结果: 失败 " + _failed + " 项");

            string text = Report.ToString();
            Console.Out.Write(text);
            Console.Out.Flush();

            try
            {
                string path = Path.Combine(Path.GetTempPath(), "机械臂轨迹_selftest.log");
                File.WriteAllText(path, text, new UTF8Encoding(false));
                Console.Out.WriteLine("报告: " + path);
            }
            catch (Exception)
            {
            }

            return _failed == 0 ? 0 : 1;
        }

        private static void Check(string name, bool ok, string detail)
        {
            if (ok)
            {
                Report.AppendLine("  [通过] " + name);
            }
            else
            {
                _failed++;
                Report.AppendLine("  [失败] " + name + "  " + detail);
            }
        }

        private static void TestCrc()
        {
            byte[] data = Encoding.ASCII.GetBytes("123456789");
            ushort crc = Crc16.Compute(data, 0, data.Length);
            Check("CRC16/CCITT-FALSE 标准向量", crc == 0x29B1, "得到 0x" + crc.ToString("X4"));
        }

        private static void TestBinaryFrame()
        {
            float[] left = { 1.00f, -2.50f, 3.25f, 4.00f, 5.00f };
            float[] right = { -1.00f, 2.00f, -3.00f, 4.50f, 0.50f };
            byte[] frame = BuildFrame(1234, left, right, 3);

            FrameParser parser = new FrameParser(Clock);
            int seen = 0;
            JointSample captured = null;
            parser.OnSample = delegate(JointSample sample)
            {
                seen++;
                captured = sample;
            };

            byte[] garbage = { 0x00, 0x7F, 0xAA, 0x10 };
            parser.Feed(garbage, garbage.Length);
            for (int i = 0; i < frame.Length; i++)
            {
                byte[] one = { frame[i] };
                parser.Feed(one, 1);
            }

            Check("二进制帧可解出一帧", seen == 1 && captured != null, "seen=" + seen);
            if (captured == null) return;
            bool valuesOk = true;
            for (int i = 0; i < 5; i++)
            {
                if (Math.Abs(captured.Joints[i] - left[i]) > 0.011f) valuesOk = false;
                if (Math.Abs(captured.Joints[i + 5] - right[i]) > 0.011f) valuesOk = false;
            }
            Check("二进制帧角度与掩码正确", valuesOk && captured.Mask == 3 && captured.Seq == 1234,
                "mask=" + captured.Mask + " seq=" + captured.Seq);
        }

        private static void TestTextLine()
        {
            byte[] line = Encoding.ASCII.GetBytes("$J,7,1.5,-2.25,3,4,5,6,7,8,9,10\n");
            FrameParser parser = new FrameParser(Clock);
            JointSample captured = null;
            parser.OnSample = delegate(JointSample sample) { captured = sample; };
            parser.Feed(line, line.Length);

            bool ok = captured != null
                      && captured.Seq == 7
                      && captured.Mask == 3
                      && Math.Abs(captured.Joints[0] - 1.5f) < 0.001
                      && Math.Abs(captured.Joints[9] - 10.0f) < 0.001;
            Check("文本行解析", ok, captured == null ? "未解出" : "首值=" + captured.Joints[0]);
        }

        private static void TestCorruption()
        {
            byte[] frame = BuildFrame(1, new float[5], new float[5], 3);
            frame[12] ^= 0xFF;
            FrameParser parser = new FrameParser(Clock);
            int seen = 0;
            parser.OnSample = delegate(JointSample sample) { seen++; };
            parser.Feed(frame, frame.Length);
            Check("CRC 错误帧被丢弃", seen == 0 && parser.CrcErrors >= 1, "seen=" + seen + " crc=" + parser.CrcErrors);
        }

        private static void TestRecorder()
        {
            string dir = Path.Combine(Path.GetTempPath(), "arm_traj_selftest_" + DateTime.Now.Ticks.ToString(CultureInfo.InvariantCulture));
            ArmRecorder recorder = ArmRecorder.Start(dir, "左臂", "selftest", false);
            JointSample sample = new JointSample();
            sample.Mask = 3;
            sample.Seq = 9;
            sample.TMs = 12.5;
            for (int i = 0; i < 5; i++) sample.Joints[i] = i + 0.25f;
            for (int i = 0; i < 5; i++) sample.Joints[i + 5] = 100f + i;
            for (int i = 0; i < 5; i++) recorder.Add(sample, 0);
            recorder.Stop();
            recorder.Dispose();

            bool exists = File.Exists(recorder.FilePath);
            string content = exists ? File.ReadAllText(recorder.FilePath) : string.Empty;
            string[] lines = exists ? File.ReadAllLines(recorder.FilePath) : new string[0];
            int dataLines = 0;
            for (int i = 0; i < lines.Length; i++)
            {
                if (lines[i].Length > 0 && lines[i][0] != '#') dataLines++;
            }
            byte[] head = exists ? ReadHead(recorder.FilePath, 3) : new byte[0];

            Check("日志文件已生成", exists, recorder.FilePath);
            Check("日志数据行数 = 5", dataLines == 5, "dataLines=" + dataLines);
            Check("日志页脚统计正确", content.Contains("# 记录点数: 5"), "缺少点数页脚");
            Check("日志为 UTF-8 无 BOM", head.Length == 3 && !(head[0] == 0xEF && head[1] == 0xBB && head[2] == 0xBF), "检测到 BOM");

            /* ---- 空格键控制记录：选中哪只臂，空格只记哪只臂 ---- */
            string spaceDir = Path.Combine(Path.GetTempPath(), "arm_space_" + DateTime.Now.Ticks.ToString("x"));
            Directory.CreateDirectory(spaceDir);
            MainForm form = new MainForm();
            try
            {
                form.TestSetLogDir(spaceDir);
                float[] lv = new float[] { 1.25f, 2.5f, 3.75f, 4f, 5f };
                float[] rv = new float[] { -1.25f, -2.5f, -3.75f, -4f, -5f };
                byte[] frameBytes = BuildFrame(7, lv, rv, 3);

                // 只选中左臂 → 空格开始 → 喂 5 帧 → 空格停止
                form.TestSelectArm(0, true);
                form.TestPressSpace();
                Check("空格键开始记录", form.TestIsRecording, "未进入记录状态");
                for (int i = 0; i < 5; i++) form.TestFeedSamples(frameBytes);
                form.TestPressSpace();
                Check("空格键停止记录", !form.TestIsRecording, "未停止记录");

                string[] leftFiles = Directory.GetFiles(spaceDir, "左臂轨迹_*.txt");
                string[] rightFiles = Directory.GetFiles(spaceDir, "右臂轨迹_*.txt");
                Check("左臂单独记录只生成左臂文件", leftFiles.Length == 1 && rightFiles.Length == 0,
                    "左=" + leftFiles.Length + " 右=" + rightFiles.Length);
                Check("左臂日志含 5 行数据", leftFiles.Length == 1 && CountDataRows(leftFiles[0]) == 5,
                    leftFiles.Length == 1 ? "行数=" + CountDataRows(leftFiles[0]) : "无文件");
                Check("左臂日志只含左臂角度", leftFiles.Length == 1 && File.ReadAllText(leftFiles[0]).Contains(" 1.250 2.500 3.750 4.000 5.000"),
                    "角度列不匹配");

                // 改选右臂 → 空格开始 → 喂 5 帧 → 空格停止
                form.TestSelectArm(0, false);
                form.TestSelectArm(1, true);
                form.TestPressSpace();
                for (int i = 0; i < 5; i++) form.TestFeedSamples(frameBytes);
                form.TestPressSpace();

                leftFiles = Directory.GetFiles(spaceDir, "左臂轨迹_*.txt");
                rightFiles = Directory.GetFiles(spaceDir, "右臂轨迹_*.txt");
                Check("右臂单独记录只生成右臂文件", rightFiles.Length == 1 && leftFiles.Length == 1,
                    "左=" + leftFiles.Length + " 右=" + rightFiles.Length);
                Check("右臂日志只含右臂角度", rightFiles.Length == 1 && File.ReadAllText(rightFiles[0]).Contains(" -1.250 -2.500 -3.750 -4.000 -5.000"),
                    "角度列不匹配");
            }
            finally
            {
                try { form.TestStopAll(); form.Dispose(); } catch (Exception) { }
                try { Directory.Delete(spaceDir, true); } catch (Exception) { }
            }
            Report.AppendLine("  日志样例: " + (dataLines > 0 ? lines[lines.Length - 9 < 0 ? 0 : lines.Length - 9] : "(空)"));
        }

        private static byte[] ReadHead(string path, int count)
        {
            byte[] buffer = new byte[count];
            using (FileStream stream = File.OpenRead(path))
            {
                int read = stream.Read(buffer, 0, count);
                if (read != count) Array.Resize(ref buffer, read);
            }
            return buffer;
        }

        private static int CountDataRows(string path)
        {
            int rows = 0;
            foreach (string line in File.ReadAllLines(path))
            {
                if (line.Length == 0 || line[0] == '#') continue;
                rows++;
            }
            return rows;
        }

        private static byte[] BuildFrame(int seq, float[] left, float[] right, int mask)
        {
            int arms = ((mask & 1) != 0 ? 1 : 0) + ((mask & 2) != 0 ? 1 : 0);
            int payload = 1 + 10 * arms;
            byte[] frame = new byte[9 + payload];
            frame[0] = 0xAA;
            frame[1] = 0x55;
            frame[2] = 0x01;
            frame[3] = 0x01;
            frame[4] = (byte)(seq & 0xFF);
            frame[5] = (byte)((seq >> 8) & 0xFF);
            frame[6] = (byte)payload;
            frame[7] = (byte)mask;

            int p = 8;
            for (int arm = 0; arm < 2; arm++)
            {
                if ((mask & (1 << arm)) == 0) continue;
                float[] values = arm == 0 ? left : right;
                for (int joint = 0; joint < 5; joint++)
                {
                    short raw = (short)Math.Round(values[joint] * 100.0);
                    frame[p] = (byte)(raw & 0xFF);
                    frame[p + 1] = (byte)((raw >> 8) & 0xFF);
                    p += 2;
                }
            }

            ushort crc = Crc16.Compute(frame, 2, 5 + payload);
            frame[7 + payload] = (byte)(crc & 0xFF);
            frame[8 + payload] = (byte)((crc >> 8) & 0xFF);
            return frame;
        }
    }
}
