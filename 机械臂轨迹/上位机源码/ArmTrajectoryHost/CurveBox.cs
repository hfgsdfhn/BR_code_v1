using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;

namespace ArmTrajectory
{
    internal sealed class CurveBox : Control
    {
        private bool _checked = true;

        public CurveBox()
        {
            SetStyle(ControlStyles.AllPaintingInWmPaint | ControlStyles.OptimizedDoubleBuffer |
                     ControlStyles.UserPaint | ControlStyles.ResizeRedraw, true);
            Size = new Size(20, 20);
            Cursor = Cursors.Hand;
            TabStop = false;
        }

        public event EventHandler CheckedChanged;

        [System.ComponentModel.DefaultValue(true)]
        [System.ComponentModel.DesignerSerializationVisibility(System.ComponentModel.DesignerSerializationVisibility.Hidden)]
        public bool Checked
        {
            get { return _checked; }
            set
            {
                if (_checked == value) return;
                _checked = value;
                Invalidate();
                EventHandler handler = CheckedChanged;
                if (handler != null) handler(this, EventArgs.Empty);
            }
        }

        protected override void OnClick(EventArgs e)
        {
            Checked = !Checked;
            base.OnClick(e);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            Rectangle box = new Rectangle(2, 2, Width - 5, Height - 5);

            using (GraphicsPath path = Rounded(box))
            {
                if (_checked)
                {
                    using (SolidBrush fill = new SolidBrush(Color.FromArgb(60, Theme.Accent)))
                    {
                        g.FillPath(fill, path);
                    }
                    using (Pen border = new Pen(Theme.Accent, 1.3f))
                    {
                        g.DrawPath(border, path);
                    }
                    using (Pen tick = new Pen(Color.White, 1.9f))
                    {
                        g.DrawLines(tick, new PointF[]
                        {
                            new PointF(box.Left + 3.2f, box.Top + box.Height * 0.55f),
                            new PointF(box.Left + box.Width * 0.44f, box.Top + box.Height * 0.78f),
                            new PointF(box.Left + box.Width - 3.0f, box.Top + box.Height * 0.26f)
                        });
                    }
                }
                else
                {
                    using (Pen border = new Pen(Theme.Border, 1.3f))
                    {
                        g.DrawPath(border, path);
                    }
                }
            }
        }

        private static GraphicsPath Rounded(Rectangle bounds)
        {
            int radius = 5;
            GraphicsPath path = new GraphicsPath();
            int diameter = radius * 2;
            path.AddArc(bounds.Left, bounds.Top, diameter, diameter, 180, 90);
            path.AddArc(bounds.Right - diameter, bounds.Top, diameter, diameter, 270, 90);
            path.AddArc(bounds.Right - diameter, bounds.Bottom - diameter, diameter, diameter, 0, 90);
            path.AddArc(bounds.Left, bounds.Bottom - diameter, diameter, diameter, 90, 90);
            path.CloseFigure();
            return path;
        }
    }
}
