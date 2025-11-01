using System;
using System.Text;
using System.Windows;
using System.Windows.Controls;
using System.Windows.Data;
using System.Windows.Documents;
using System.Windows.Input;
using System.Windows.Media;
using System.Windows.Media.Imaging;
using System.Windows.Navigation;
using System.Windows.Shapes;

using System.IO.Ports;
using System.Windows.Threading;

namespace WpfRobotikaOtomasi
{
    public partial class MainWindow : Window
    {
        private SerialPort serialPort = null!; // initialized with null-forgiving operator
        private bool isConnected = false;

        // prevent sending when we programmatically change sliders
        private bool suppressSend = false;

        // prevent ForwardKinematics from overwriting user-entered Qx/Qy when applying IK
        private bool suppressQUpdate = false;

        // prevent ForwardKinematics from calling UpdateIKDisplay while we are applying IK (avoid feedback)
        private bool suppressIKUpdate = false;

        // flag to prevent re-entrancy during slider applies in UpdateIKDisplay
        private bool isApplyingSolution = false;

        // cache last IK inputs/outputs to make Run idempotent
        private double cachedQx = double.NaN;
        private double cachedQy = double.NaN;
        private double cachedPhiDeg = double.NaN;
        private double[] cached_t1s = new double[2];
        private double[] cached_t2s = new double[2];
        private double[] cached_t3s = new double[2];
        private bool haveCachedIK = false;

        public MainWindow()
        {
            InitializeComponent();
            InitializeSerialPort();

            // Set default values for Min and Max for each servo
            txtMin0.Text = "2380";  // Default Min
            txtMax0.Text = "570";   // Default Max

            txtMin1.Text = "2410";
            txtMax1.Text = "510";

            txtMin2.Text = "2450";
            txtMax2.Text = "610";

            txtMin3.Text = "2360";
            txtMax3.Text = "560";

            // Slider configuration for each servo -> allow decimals
            sliderPW0.Minimum = 0;
            sliderPW0.Maximum = 180;
            sliderPW0.TickFrequency = 0.01;
            sliderPW0.IsSnapToTickEnabled = false;
            sliderPW0.SmallChange = 0.1;
            sliderPW0.LargeChange = 1;

            sliderPW1.Minimum = -90;
            sliderPW1.Maximum = 90;
            sliderPW1.TickFrequency = 0.01;
            sliderPW1.IsSnapToTickEnabled = false;
            sliderPW1.SmallChange = 0.1;
            sliderPW1.LargeChange = 1;

            sliderPW2.Minimum = -90;
            sliderPW2.Maximum = 90;
            sliderPW2.TickFrequency = 0.01;
            sliderPW2.IsSnapToTickEnabled = false;
            sliderPW2.SmallChange = 0.1;
            sliderPW2.LargeChange = 1;

            sliderPW3.Minimum = -90;
            sliderPW3.Maximum = 90;
            sliderPW3.TickFrequency = 0.01;
            sliderPW3.IsSnapToTickEnabled = false;
            sliderPW3.SmallChange = 0.1;
            sliderPW3.LargeChange = 1;

            // Set initial slider positions and textboxes
            sliderPW0.Value = 90;
            txtSudut0.Text = "90.00";
            txtInterpolasi0.Text = "1470.00";

            sliderPW1.Value = 0;
            txtSudut1.Text = "0.00";
            txtInterpolasi1.Text = "2450.00";

            sliderPW2.Value = 0;
            txtSudut2.Text = "0.00";
            txtInterpolasi2.Text = "1530.00";

            sliderPW3.Value = 0;
            txtSudut3.Text = "0.00";
            txtInterpolasi3.Text = "1450.00";

            // Event handlers for updating each servo's value
            sliderPW0.ValueChanged += SliderPW0_ValueChanged;
            sliderPW1.ValueChanged += SliderPW1_ValueChanged;
            sliderPW2.ValueChanged += SliderPW2_ValueChanged;
            sliderPW3.ValueChanged += SliderPW3_ValueChanged;

            // Handle TextBox changes for Min, Max, and Sudut for each servo
            txtMin0.TextChanged += (sender, e) => UpdateMinMax0();
            txtMax0.TextChanged += (sender, e) => UpdateMinMax0();
            txtMin1.TextChanged += (sender, e) => UpdateMinMax1();
            txtMax1.TextChanged += (sender, e) => UpdateMinMax1();
            txtMin2.TextChanged += (sender, e) => UpdateMinMax2();
            txtMax2.TextChanged += (sender, e) => UpdateMinMax2();
            txtMin3.TextChanged += (sender, e) => UpdateMinMax3();
            txtMax3.TextChanged += (sender, e) => UpdateMinMax3();

            // Isi COM list
            cmbPorts.ItemsSource = SerialPort.GetPortNames();
            if (cmbPorts.Items.Count > 0) cmbPorts.SelectedIndex = 0;

            // Tutup port saat window ditutup (biar COM gak ngunci)
            this.Closing += (_, __) => { try { if (serialPort?.IsOpen == true) serialPort.Close(); } catch { } };

            // compute initial forward kinematics (will also set Qx/Qy)
            ForwardKinematics();
        }

        // === Parameter robot ===
        double a1 = 120; // default panjang joint 1 (fallback)
        double a2 = 128; // updated panjang joint 2 (fallback)
        double a3 = 85;  // added default for link 3 (end-effector)
        private double min0 = 2380, max0 = 570;
        private double min1 = 2450, max1 = 510;
        private double min2 = 2450, max2 = 610;
        private double min3 = 2360, max3 = 560;

        private void InitializeSerialPort()
        {
            serialPort = new SerialPort
            {
                BaudRate = 115200,
                Parity = Parity.None,
                DataBits = 8,
                StopBits = StopBits.One,
                Handshake = Handshake.None,
                DtrEnable = true,
                RtsEnable = true,
                Encoding = Encoding.ASCII
            };
            serialPort.DataReceived += (s, e) => { try { _ = serialPort.ReadExisting(); } catch { } };
        }

        private void BtnConnect_Click(object sender, RoutedEventArgs e)
        {
            if (!isConnected)
            {
                try
                {
                    if (cmbPorts.SelectedItem == null)
                    {
                        MessageBox.Show("Pilih COM port dulu.");
                        return;
                    }

                    serialPort.PortName = cmbPorts.SelectedItem.ToString();
                    serialPort.Open();
                    isConnected = true;
                    btnConnect.Content = "Disconnect";

                    // === Kirim posisi awal servo saat konek ===
                    SendCommand("#0", 1480);
                    SendCommand("#1", 740);
                    SendCommand("#2", 1530);
                    SendCommand("#3", 1450);
                }
                catch (Exception ex)
                {
                    MessageBox.Show("Error membuka port: " + ex.Message);
                }
            }
            else
            {
                try
                {
                    if (serialPort.IsOpen) serialPort.Close();
                    isConnected = false;
                    btnConnect.Content = "Open Port";
                }
                catch (Exception ex)
                {
                    MessageBox.Show("Error menutup port: " + ex.Message);
                }
            }
        }

        private void btn_originPose_Click(object sender, RoutedEventArgs e)
        {
            try
            {
                // Reset sliders 0, 2 and 3 to their midpoints without triggering real-time sends.
                suppressSend = true;
                sliderPW0.Value = (sliderPW0.Minimum + sliderPW0.Maximum) / 2.0; // 0..180 -> 90
                sliderPW2.Value = (sliderPW2.Minimum + sliderPW2.Maximum) / 2.0; // -90..90 -> 0
                sliderPW3.Value = (sliderPW3.Minimum + sliderPW3.Maximum) / 2.0; // -90..90 -> 0
                suppressSend = false;

                if (serialPort != null && serialPort.IsOpen)
                {
                    // Send origin pulse widths to the robot (keeps existing behavior)
                    SendCommand("#0", 1480);
                    SendCommand("#1", 740);
                    SendCommand("#2", 1530);
                    SendCommand("#3", 1450);

                    MessageBox.Show("Robot kembali ke origin pose.", "Origin Pose", MessageBoxButton.OK, MessageBoxImage.Information);
                }
                else
                {
                    MessageBox.Show("Port belum terbuka. Slider 0, 2, dan 3 direset ke origin. Silakan Connect untuk mengirim ke robot.", "Origin Pose", MessageBoxButton.OK, MessageBoxImage.Information);
                }
            }
            catch (Exception ex)
            {
                MessageBox.Show("Error mengirim origin pose: " + ex.Message, "Error", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        private void txt_a1_LostFocus(object sender, RoutedEventArgs e)
        {
            if (double.TryParse(txt_a1.Text, out double val))
            {
                a1 = val;
            }
            else
            {
                MessageBox.Show("Input a1 harus berupa angka.", "Error", MessageBoxButton.OK, MessageBoxImage.Warning);
                txt_a1.Text = a1.ToString();
            }
        }

        private void txt_a2_LostFocus(object sender, RoutedEventArgs e)
        {
            if (double.TryParse(txt_a2.Text, out double val))
            {
                a2 = val;
            }
            else
            {
                MessageBox.Show("Input a2 harus berupa angka.", "Error", MessageBoxButton.OK, MessageBoxImage.Warning);
                txt_a2.Text = a2.ToString();
            }
        }

        private void txt_a3_LostFocus(object sender, RoutedEventArgs e)
        {
            if (double.TryParse(txt_a3.Text, out double val))
            {
                a3 = val;
            }
            else
            {
                MessageBox.Show("Input a3 harus berupa angka.", "Error", MessageBoxButton.OK, MessageBoxImage.Warning);
                txt_a3.Text = a3.ToString();
            }
        }

        // small helper for nearly-equal
        private static bool NearlyEqual(double a, double b, double eps = 1e-6) => Math.Abs(a - b) <= eps;

        // Updated ForwardKinematics: compute both P (wrist) and Q (end-effector) using θ1,θ2,θ3
        private void ForwardKinematics()
        {
            // Angles in degrees derived from current sliders
            double theta1 = 180 - sliderPW0.Value;   // servo 0 dibalik
            double theta2 = -sliderPW2.Value;        // servo 2 dibalik
            double theta3 = -sliderPW3.Value;        // servo 3 mapping

            // phi (end-effector orientation) in degrees
            double phiDeg = theta1 + theta2 + theta3;

            // lengths (allow UI override if present)
            double a1_l = double.TryParse(txt_a1.Text, out double tmpA1) ? tmpA1 : a1;
            double a2_l = double.TryParse(txt_a2.Text, out double tmpA2) ? tmpA2 : a2;
            double a3_l = double.TryParse(txt_a3.Text, out double tmpA3) ? tmpA3 : a3;

            // compute wrist point P (two-link contribution)
            double t1rad = theta1 * Math.PI / 180.0;
            double t2rad = theta2 * Math.PI / 180.0;
            double t3rad = theta3 * Math.PI / 180.0;

            // Q (end effector) using full 3-DoF formula
            double qx = a1_l * Math.Cos(t1rad) + a2_l * Math.Cos(t1rad + t2rad) + a3_l * Math.Cos(t1rad + t2rad + t3rad);
            double qy = a1_l * Math.Sin(t1rad) + a2_l * Math.Sin(t1rad + t2rad) + a3_l * Math.Sin(t1rad + t2rad + t3rad);

            // wrist point P if needed/displayed (Px,Py)
            double px = a1_l * Math.Cos(t1rad) + a2_l * Math.Cos(t1rad + t2rad);
            double py = a1_l * Math.Sin(t1rad) + a2_l * Math.Sin(t1rad + t2rad);

            // tampilkan (presisi float)
            txt_px.Text = px.ToString("F2");
            txt_py.Text = py.ToString("F2");

            // update Qx/Qy (if controls exist in XAML) - only when not suppressed
            try
            {
                if (!suppressQUpdate)
                {
                    TxtQx.Text = qx.ToString("F2");
                    TxtQy.Text = qy.ToString("F2");
                }
            }
            catch { /* ignore if controls not present */ }

            // Update IK textboxes (tampilkan solusi) but DON'T apply sliders here to avoid loops
            if (!suppressIKUpdate && !isApplyingSolution)
            {
                UpdateIKDisplay(applyToSliders: false, sendAfterApply: false);
            }
        }

        // compute both IK solutions given Qx,Qy and phi (returns degrees t1,t2,t3 for both solutions)
        private void ComputeIKSolutionsFromQ(double qx, double qy, double phiDeg,
            out double t1s1Deg, out double t2s1Deg, out double t3s1Deg,
            out double t1s2Deg, out double t2s2Deg, out double t3s2Deg)
        {
            // convert phi to radians
            double phi = phiDeg * Math.PI / 180.0;

            // wrist point P = Q - a3 * [cos(phi), sin(phi)]
            double a1_l = double.TryParse(txt_a1.Text, out double tmpA1) ? tmpA1 : a1;
            double a2_l = double.TryParse(txt_a2.Text, out double tmpA2) ? tmpA2 : a2;
            double a3_l = double.TryParse(txt_a3.Text, out double tmpA3) ? tmpA3 : a3;

            double px = qx - a3_l * Math.Cos(phi);
            double py = qy - a3_l * Math.Sin(phi);

            // 2-link IK for wrist point P
            double D = (px * px + py * py - a1_l * a1_l - a2_l * a2_l) / (2 * a1_l * a2_l);
            // clamp numerical errors
            if (D > 1.0) D = 1.0;
            if (D < -1.0) D = -1.0;

            double t2_1 = Math.Acos(D);
            double t2_2 = -Math.Acos(D);

            double t1_1 = Math.Atan2(py, px) - Math.Atan2(a2_l * Math.Sin(t2_1), a1_l + a2_l * Math.Cos(t2_1));
            double t1_2 = Math.Atan2(py, px) - Math.Atan2(a2_l * Math.Sin(t2_2), a1_l + a2_l * Math.Cos(t2_2));

            double t3_1 = phi - (t1_1 + t2_1);
            double t3_2 = phi - (t1_2 + t2_2);

            t1s1Deg = t1_1 * 180.0 / Math.PI;
            t2s1Deg = t2_1 * 180.0 / Math.PI;
            t3s1Deg = t3_1 * 180.0 / Math.PI;

            t1s2Deg = t1_2 * 180.0 / Math.PI;
            t2s2Deg = t2_2 * 180.0 / Math.PI;
            t3s2Deg = t3_2 * 180.0 / Math.PI;
        }

        // Update IK display, optionally apply solution to sliders and send commands
        // solutionIndex: 1 or 2
        private void UpdateIKDisplay(bool applyToSliders, bool sendAfterApply = true, int solutionIndex = 1)
        {
            // If a previous apply is in progress, ignore further apply requests
            if (applyToSliders && isApplyingSolution) return;

            // Read Qx/Qy from UI (prefer TxtQx/TxtQy), otherwise derive from px/py + a3
            double qx = 0, qy = 0;
            bool haveQ = double.TryParse(GetTextSafe("TxtQx"), out qx) && double.TryParse(GetTextSafe("TxtQy"), out qy);

            if (!haveQ)
            {
                if (!double.TryParse(txt_px.Text, out double px) || !double.TryParse(txt_py.Text, out double py))
                    return;
                // compute Q from current wrist P and phi (phi taken from sliders)
                double theta1 = 180 - sliderPW0.Value;
                double theta2 = -sliderPW2.Value;
                double theta3 = -sliderPW3.Value;
                double phiDegFallback = theta1 + theta2 + theta3;
                double phiRad = phiDegFallback * Math.PI / 180.0;
                double a3_l = double.TryParse(txt_a3.Text, out double tmpA3) ? tmpA3 : a3;
                qx = px + a3_l * Math.Cos(phiRad);
                qy = py + a3_l * Math.Sin(phiRad);
                // haveQ remains false (but qx,qy computed)
            }

            // Decide phi to use for IK:
            // - If cache exists and qx,qy match cache => reuse cachedPhiDeg
            // - Otherwise use current slider orientation (so first Run uses current slider phi)
            bool inputsMatchCache = haveCachedIK && NearlyEqual(qx, cachedQx, 1e-4) && NearlyEqual(qy, cachedQy, 1e-4);
            double phiDegrees;
            if (inputsMatchCache)
            {
                phiDegrees = cachedPhiDeg;
            }
            else
            {
                // take phi from current sliders (this is the phi user had when pressing Run)
                double curTheta1 = 180 - sliderPW0.Value;
                double curTheta2 = -sliderPW2.Value;
                double curTheta3 = -sliderPW3.Value;
                phiDegrees = curTheta1 + curTheta2 + curTheta3;
            }

            // Compute or reuse IK solutions based on whether inputs (Qx,Qy) changed
            double t1s1, t2s1, t3s1, t1s2, t2s2, t3s2;
            if (inputsMatchCache)
            {
                t1s1 = cached_t1s[0];
                t2s1 = cached_t2s[0];
                t3s1 = cached_t3s[0];
                t1s2 = cached_t1s[1];
                t2s2 = cached_t2s[1];
                t3s2 = cached_t3s[1];
            }
            else
            {
                ComputeIKSolutionsFromQ(qx, qy, phiDegrees,
                    out t1s1, out t2s1, out t3s1,
                    out t1s2, out t2s2, out t3s2);

                // update cache to this Q+phi and solutions
                cachedQx = qx;
                cachedQy = qy;
                cachedPhiDeg = phiDegrees;
                cached_t1s[0] = t1s1; cached_t2s[0] = t2s1; cached_t3s[0] = t3s1;
                cached_t1s[1] = t1s2; cached_t2s[1] = t2s2; cached_t3s[1] = t3s2;
                haveCachedIK = true;
            }

            // show both solutions
            txt_theta1_sol1.Text = t1s1.ToString("F2");
            txt_theta2_sol1.Text = t2s1.ToString("F2");
            try { txt_theta3_sol1.Text = t3s1.ToString("F2"); } catch { }

            txt_theta1_sol2.Text = t1s2.ToString("F2");
            txt_theta2_sol2.Text = t2s2.ToString("F2");
            try { txt_theta3_sol2.Text = t3s2.ToString("F2"); } catch { }

            try { txt_sum_sol1.Text = (t1s1 + t2s1 + t3s1).ToString("F2"); } catch { txt_sum_sol1.Text = "N/A"; }
            try { txt_sum_sol2.Text = (t1s2 + t2s2 + t3s2).ToString("F2"); } catch { txt_sum_sol2.Text = "N/A"; }

            if (applyToSliders)
            {
                isApplyingSolution = true;

                // Always pick from cache if inputs matched; otherwise use newly computed values (already cached above)
                bool useCache = haveCachedIK && NearlyEqual(cachedQx, qx, 1e-6) && NearlyEqual(cachedQy, qy, 1e-6);

                double theta1 = (solutionIndex == 2) ? (useCache ? cached_t1s[1] : t1s2) : (useCache ? cached_t1s[0] : t1s1);
                double theta2 = (solutionIndex == 2) ? (useCache ? cached_t2s[1] : t2s2) : (useCache ? cached_t2s[0] : t2s1);
                double theta3 = (solutionIndex == 2) ? (useCache ? cached_t3s[1] : t3s2) : (useCache ? cached_t3s[0] : t3s1);

                suppressSend = true;
                suppressQUpdate = true;
                suppressIKUpdate = true;

                double targetSlider0 = Math.Clamp(180.0 - theta1, sliderPW0.Minimum, sliderPW0.Maximum);
                double targetSlider2 = Math.Clamp(-theta2, sliderPW2.Minimum, sliderPW2.Maximum);
                double targetSlider3 = Math.Clamp(-theta3, sliderPW3.Minimum, sliderPW3.Maximum);

                sliderPW0.Value = targetSlider0;
                sliderPW2.Value = targetSlider2;
                sliderPW3.Value = targetSlider3;

                // update displayed sudut / interpolasi
                double sudut0 = 180.0 - targetSlider0;
                double y0 = min0 + (max0 - min0) * (sudut0 / 180.0);
                txtSudut0.Text = sudut0.ToString("F2");
                txtInterpolasi0.Text = y0.ToString("F2");

                double sudut2 = -targetSlider2;
                double y2 = min2 + (max2 - min2) * ((sudut2 - (-90)) / 180.0);
                txtSudut2.Text = sudut2.ToString("F2");
                txtInterpolasi2.Text = y2.ToString("F2");

                double sudut3 = -targetSlider3;
                double y3 = min3 + (max3 - min3) * ((sudut3 - (-90)) / 180.0);
                txtSudut3.Text = sudut3.ToString("F2");
                txtInterpolasi3.Text = y3.ToString("F2");

                // recompute and show Px,Py and Qx,Qy from applied thetas (stabilize cache to applied orientation)
                double a1_l = double.TryParse(txt_a1.Text, out double tmpA1) ? tmpA1 : a1;
                double a2_l = double.TryParse(txt_a2.Text, out double tmpA2) ? tmpA2 : a2;
                double a3_l = double.TryParse(txt_a3.Text, out double tmpA3) ? tmpA3 : a3;

                double t1rad = theta1 * Math.PI / 180.0;
                double t2rad = theta2 * Math.PI / 180.0;
                double t3rad = theta3 * Math.PI / 180.0;

                double pxCalc = a1_l * Math.Cos(t1rad) + a2_l * Math.Cos(t1rad + t2rad);
                double pyCalc = a1_l * Math.Sin(t1rad) + a2_l * Math.Sin(t1rad + t2rad);
                double qxCalc = pxCalc + a3_l * Math.Cos(t1rad + t2rad + t3rad);
                double qyCalc = pyCalc + a3_l * Math.Sin(t1rad + t2rad + t3rad);

                txt_px.Text = pxCalc.ToString("F2");
                txt_py.Text = pyCalc.ToString("F2");
                TxtQx.Text = qxCalc.ToString("F2");
                TxtQy.Text = qyCalc.ToString("F2");

                // Stabilize cache to the actual applied values so subsequent Run (any button) keeps them
                cachedQx = qxCalc;
                cachedQy = qyCalc;
                cachedPhiDeg = (theta1 + theta2 + theta3);
                cached_t1s[0] = t1s1; cached_t2s[0] = t2s1; cached_t3s[0] = t3s1;
                cached_t1s[1] = t1s2; cached_t2s[1] = t2s2; cached_t3s[1] = t3s2;
                haveCachedIK = true;

                suppressIKUpdate = false;
                suppressQUpdate = false;
                suppressSend = false;

                if (sendAfterApply)
                {
                    SendCommand("#0", y0);
                    SendCommand("#2", y2);
                    SendCommand("#3", y3);
                }

                isApplyingSolution = false;
            }
        }

        // For backward compatibility / buttons
        private void InverseKinematic1()
        {
            UpdateIKDisplay(applyToSliders: false, sendAfterApply: false);
        }

        private void InverseKinematic2()
        {
            UpdateIKDisplay(applyToSliders: false, sendAfterApply: false);
        }

        // === REALTIME SEND ===
        private void SliderPW0_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            double sudut = 180 - sliderPW0.Value;
            double y0 = min0 + (max0 - min0) * (sudut / 180.0);
            txtSudut0.Text = sudut.ToString("F2");
            txtInterpolasi0.Text = y0.ToString("F2");
            if (!suppressSend) SendCommand("#0", y0);
            ForwardKinematics();
        }

        private void SliderPW1_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            double sudut = sliderPW1.Value;
            double y1 = min1 + (max1 - min1) * (sudut - (-90)) / 180.0; // Servo 1
            txtSudut1.Text = sudut.ToString("F2");
            txtInterpolasi1.Text = y1.ToString("F2");
            if (!suppressSend) SendCommand("#1", y1);
        }

        private void SliderPW2_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            double sudut = -sliderPW2.Value;
            double y2 = min2 + (max2 - min2) * ((sudut - (-90)) / 180.0);
            txtSudut2.Text = sudut.ToString("F2");
            txtInterpolasi2.Text = y2.ToString("F2");
            if (!suppressSend) SendCommand("#2", y2);
            ForwardKinematics();
        }

        private void SliderPW3_ValueChanged(object sender, RoutedPropertyChangedEventArgs<double> e)
        {
            double sudut = -sliderPW3.Value;
            double y3 = min3 + (max3 - min3) * ((sudut - (-90)) / 180.0);
            txtSudut3.Text = sudut.ToString("F2");
            txtInterpolasi3.Text = y3.ToString("F2");
            if (!suppressSend) SendCommand("#3", y3);
            ForwardKinematics();
        }

        private void SendCommand(string servoId, double y)
        {
            if (isConnected && serialPort != null && serialPort.IsOpen)
            {
                // round saat kirim (banyak controller hanya terima integer)
                string command = $"{servoId} P{(int)Math.Round(y)} T1000 ";
                byte[] data = Encoding.ASCII.GetBytes(command + "\r\n\0");
                try
                {
                    serialPort.Write(data, 0, data.Length);
                }
                catch (Exception ex)
                {
                    MessageBox.Show("Gagal kirim: " + ex.Message);
                }
            }
        }

        private void txt_px_LostFocus(object sender, RoutedEventArgs e)
        {
            if (double.TryParse(txt_px.Text, out double px) && double.TryParse(txt_py.Text, out double py))
            {
                // Update solusi IK saat px/py berubah AND apply to sliders & send
                UpdateIKDisplay(applyToSliders: true, sendAfterApply: true, solutionIndex: 1);
            }
            else
            {
                MessageBox.Show("px dan py harus berupa angka.", "Error", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }

        private void txt_py_LostFocus(object sender, RoutedEventArgs e)
        {
            if (double.TryParse(txt_px.Text, out double px) && double.TryParse(txt_py.Text, out double py))
            {
                // Update solusi IK saat px/py berubah AND apply to sliders & send
                UpdateIKDisplay(applyToSliders: true, sendAfterApply: true, solutionIndex: 1);
            }
            else
            {
                MessageBox.Show("px dan py harus berupa angka.", "Error", MessageBoxButton.OK, MessageBoxImage.Warning);
            }
        }

        private void BtnBuka_Capit(object sender, RoutedEventArgs e)
        {
            // Format: "#channel Pposisi T1000"
            SendCommand("#4", 820);
        }

        private void BtnTutup_Capit(object sender, RoutedEventArgs e)
        {
            SendCommand("#4", 2500);
        }

        private void BtnCalcSol1_Click(object sender, RoutedEventArgs e)
        {
            UpdateIKDisplay(applyToSliders: false, sendAfterApply: false);
        }

        private void BtnRunSol1_Click(object sender, RoutedEventArgs e)
        {
            // apply solution 1 to sliders & send
            UpdateIKDisplay(applyToSliders: true, sendAfterApply: true, solutionIndex: 1);
        }

        private void BtnCalcSol2_Click(object sender, RoutedEventArgs e)
        {
            UpdateIKDisplay(applyToSliders: false, sendAfterApply: false);
        }

        private void BtnRunSol2_Click(object sender, RoutedEventArgs e)
        {
            // apply solution 2 to sliders & send
            UpdateIKDisplay(applyToSliders: true, sendAfterApply: true, solutionIndex: 2);
        }

        private void BtnCalcFromQ_Click(object sender, RoutedEventArgs e)
        {
            // Compute IK from user-entered Qx/Qy and display the two solutions (do not apply sliders)
            UpdateIKDisplay(applyToSliders: false, sendAfterApply: false);
        }

        private void BtnRunFromQ_Click(object sender, RoutedEventArgs e)
        {
            // Compute IK from Qx/Qy and apply solution 1 to sliders and send commands.
            // mark source FromQ so repeated clicks reuse applied state
            UpdateIKDisplay(applyToSliders: true, sendAfterApply: true, solutionIndex: 1);
        }

        private void UpdateMinMax0()
        {
            double.TryParse(txtMin0.Text, out min0);
            double.TryParse(txtMax0.Text, out max0);
        }

        private void UpdateMinMax1()
        {
            double.TryParse(txtMin1.Text, out min1);
            double.TryParse(txtMax1.Text, out max1);
        }

        private void UpdateMinMax2()
        {
            double.TryParse(txtMin2.Text, out min2);
            double.TryParse(txtMax2.Text, out max2);
        }

        private void UpdateMinMax3()
        {
            double.TryParse(txtMin3.Text, out min3);
            double.TryParse(txtMax3.Text, out max3);
        }

        // small helper to safely Read named TextBox value (returns empty string if not present)
        private string GetTextSafe(string name)
        {
            try
            {
                var field = this.GetType().GetField(name, System.Reflection.BindingFlags.Instance | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Public);
                if (field != null)
                {
                    var control = field.GetValue(this) as TextBox;
                    if (control != null) return control.Text;
                }
                // fallback: try FindName (useful if field not generated)
                var obj = this.FindName(name) as TextBox;
                if (obj != null) return obj.Text;
            }
            catch { }
            return string.Empty;
        }
    }
}