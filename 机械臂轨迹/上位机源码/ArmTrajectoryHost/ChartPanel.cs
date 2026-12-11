using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Text;
using System.Windows.Forms;

namespace ArmTrajectory
{
    /// <summary>实时曲线：10 条关节角度曲线，滚动窗口，自动量程。</summary>
    public sealed class ChartPanel : Control
    {
        private SampleRing _ring;
        private readonly JointSample[] _snapshot = new JointSample[32768];
        private readonly List<PointF> _points = new List<PointF>(4096);

        public readonly bool[] SeriesVisible = new bool[10];
        public double WindowSeconds = 20;
        public string Title = "关节角度 / deg";

        public ChartPanel()
        {
            DoubleBuffered = true;
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint |
                     ControlStyles.OptimizedDoubleBuffer | ControlStyles.ResizeRedraw, true);
            BackColor = Theme.ChartBg;
            for (int i = 0; i < 10; i++) SeriesVisible[i] = true;
        }

        public void Bind(SampleRing ring)
        {
            _ring = ring;
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = TextRenderingHint.ClearTypeGridFit;
            g.Clear(Theme.ChartBg);

            Rectangle plot = new Rectangle(64, 40, Width - 64 - 62, Height - 40 - 34);
            if (plot.Width < 90 || plot.Height < 70) return;

            int count = _ring == null ? 0 : _ring.Snapshot(_snapshot);
            double now = count > 0 ? _snapshot[count - 1].TMs : 0;
            double from = now - WindowSeconds * 1000.0;

            int first = 0;
            while (first < count && _snapshot[first].TMs < from) first++;

            float min = float.MaxValue;
            float max = float.MinValue;
            for (int k = first; k < count; k++)
            {
                for (int s = 0; s < 10; s++)
                {
                    if (!SeriesVisible[s]) continue;
                    float v = _snapshot[k].Joints[s];
                    if (float.IsNaN(v)) continue;
                    if (v < min) min = v;
                    if (v > max) max = v;
                }
            }

            bool hasData = min <= max;
            if (!hasData)
            {
                min = -180;
                max = 180;
            }
            else
            {
                double span = max - min;
                if (span < 8)
                {
                    double middle = (max + min) / 2.0;
                    min = (float)(middle - 4);
                    max = (float)(middle + 4);
                }
                else
                {
                    min -= (float)(span * 0.08);
                    max += (float)(span * 0.08);
                }
            }

            double range = max - min;
            if (range < 0.001) range = 1;

            using (Pen gridPen = new Pen(Theme.Grid, 1f))
            using (Pen borderPen = new Pen(Theme.Border, 1f))
            using (SolidBrush subBrush = new SolidBrush(Theme.Sub))
            using (SolidBrush textBrush = new SolidBrush(Theme.Text))
            {
                g.DrawRectangle(borderPen, plot);

                for (int i = 0; i <= 5; i++)
                {
                    double value = min + range * i / 5.0;
                    float y = plot.Bottom - (float)((value - min) / range * plot.Height);
                    g.DrawLine(gridPen, plot.Left, y, plot.Right, y);
                    g.DrawString(value.ToString("0.0"), Theme.MonoSmall, subBrush, 10, y - 7);
                }

                if (now > from)
                {
                    for (int i = 0; i <= 5; i++)
                    {
                        double t = from + (now - from) * i / 5.0;
                        float x = plot.Left + (float)((t - from) / (now - from) * plot.Width);
                        g.DrawLine(gridPen, x, plot.Top, x, plot.Bottom);
                        string label = ((t - now) / 1000.0).ToString("0.0") + " s";
                        SizeF size = g.MeasureString(label, Theme.MonoSmall);
                        g.DrawString(label, Theme.MonoSmall, subBrush, x - size.Width / 2, plot.Bottom + 6);
                    }
                }

                g.DrawString(Title, Theme.UISmall, subBrush, 16, 14);
                string info = "窗口 " + WindowSeconds.ToString("0") + " s";
                if (count > 0)
                {
                    info += "   ·   缓冲区 " + count.ToString("N0") + " 帧";
                }
                SizeF infoSize = g.MeasureString(info, Theme.UISmall);
                g.DrawString(info, Theme.UISmall, subBrush, plot.Right - infoSize.Width, 14);

                if (!hasData)
                {
                    string hint = "等待数据：选择串口后点「连接」，或勾选「演示模式」";
                    SizeF hintSize = g.MeasureString(hint, Theme.Ui);
                    g.DrawString(hint, Theme.Ui, subBrush, plot.Left + (plot.Width - hintSize.Width) / 2,
                        plot.Top + (plot.Height - hintSize.Height) / 2);
                    return;
                }

                if (now <= from) return;

                int spanPixels = Math.Max(1, plot.Width);
                int step = Math.Max(1, (count - first) / (spanPixels * 2));

                List<string> tagText = new List<string>();
                List<float> tagY = new List<float>();
                List<Color> tagColor = new List<Color>();

                for (int series = 0; series < 10; series++)
                {
                    if (!SeriesVisible[series]) continue;
                    _points.Clear();
                    PointF last = PointF.Empty;
                    for (int k = first; k < count; k += step)
                    {
                        float v = _snapshot[k].Joints[series];
                        if (float.IsNaN(v)) continue;
                        float x = plot.Left + (float)((_snapshot[k].TMs - from) / (now - from) * plot.Width);
                        float y = plot.Bottom - (float)((v - min) / range * plot.Height);
                        last = new PointF(x, y);
                        _points.Add(last);
                    }
                    if (_points.Count < 2) continue;
                    Color color = Theme.Joint(series);
                    using (Pen pen = new Pen(color, 1.6f))
                    {
                        pen.LineJoin = LineJoin.Round;
                        g.DrawLines(pen, _points.ToArray());
                    }
                    using (SolidBrush dot = new SolidBrush(color))
                    {
                        g.FillEllipse(dot, last.X - 2.5f, last.Y - 2.5f, 5f, 5f);
                    }
                    tagText.Add((series < 5 ? "" : "") + Theme.JointNames[series % 5]);
                    tagY.Add(last.Y);
                    tagColor.Add(color);
                }

                int tagCount = tagText.Count;
                List<int> order = new List<int>(tagCount);
                for (int t = 0; t < tagCount; t++) order.Add(t);
                order.Sort(delegate(int a, int b) { return tagY[a].CompareTo(tagY[b]); });

                float previousY = float.MinValue;
                for (int t = 0; t < tagCount; t++)
                {
                    int index = order[t];
                    float tagYValue = tagY[index];
                    if (tagYValue < previousY + 14f) tagYValue = previousY + 14f;
                    if (tagYValue > plot.Bottom - 4) tagYValue = plot.Bottom - 4;
                    previousY = tagYValue;
                    SizeF tagSize = g.MeasureString(tagText[index], Theme.UISmall);
                    using (SolidBrush tagBrush = new SolidBrush(tagColor[index]))
                    {
                        g.DrawString(tagText[index], Theme.UISmall, tagBrush, plot.Right + 8, tagYValue - tagSize.Height / 2);
                    }
                }
            }
        }
    }
}
