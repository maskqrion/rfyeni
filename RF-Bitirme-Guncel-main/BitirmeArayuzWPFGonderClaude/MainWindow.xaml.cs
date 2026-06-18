using System;
using System.Windows;
using System.Windows.Media.Imaging;
using Microsoft.Win32;
using System.IO;
using System.Threading.Tasks;
using System.Threading;
using System.IO.Ports;
using System.Windows.Controls;
using System.Collections.Generic;
using System.Linq;

namespace ProjeWpf1
{
    public partial class MainWindow : Window
    {
        // --------------------------------------------------------------------------------
        // [DONANIM DEĞİŞKENLERİ]
        // PICO ile haberleşecek seri port nesnesi. CONNECT butonuyla seçilen porta göre dinamik kurulur.
        private SerialPort? _serialPort;

        // Pico'dan parça parça gelen baytları biriktirip 32 byte'lık tam çerçeveye tamamlamak için tampon.
        // O(1) Queue (Peek/Dequeue) — no memory-shifting on alignment resync.
        private readonly Queue<byte> _rxBuffer = new Queue<byte>();
        // Lock token guarding _rxBuffer against concurrent access between SerialPort ThreadPool and UI thread.
        private readonly object _bufferLock = new object();

        // Kullanıcının bilgisayardan seçtiği fotoğrafın Nextion'daki ID'sini tutar.
        // Başlangıçta 255 atıyoruz ki "henüz resim seçilmediğini" anlayabilelim.
        private byte _secilenFotoId = 255;

        // Debounce timestamp for 0x07 emergency frames — collapses the Pico's 4x burst into one alert.
        private DateTime _lastEmergencyTime = DateTime.MinValue;

        // Debounce timestamp for 0x08 gas alarm — throttles the 4x burst + 1s re-sends to one hit per 3s.
        private DateTime _lastGasAlarmTime = DateTime.MinValue;

        // Rolling 8-bit global TX counter embedded into frame[29] for PDR/signal stats on Nextion t1.
        private byte _globalTxCount = 0;

        // Set true only on user-initiated disconnect so the RX worker's catch can exit silently (no red error).
        private volatile bool _intentionalDisconnect = false;

        // Keep-alive heartbeat timer — sends 0x00 status poll every 2s to defeat Pico's 5s watchdog.
        private System.Windows.Threading.DispatcherTimer? _heartbeatTimer;

        // ─── PHASE-1 TX DIAGNOSTICS ─────────────────────────────────────────────────
        // Counters surfaced live in the status bar and persisted to wpf_tx_diag.log so a
        // transient TX error is not overwritten by the next 2s heartbeat line.
        private long _txAttempted = 0;   // frames handed to SendPacketToHardware
        private long _txSucceeded = 0;   // port.Write returned without throwing
        private long _txExceptions = 0;  // port.Write threw (e.g. TimeoutException)
        private long _txPortLost = 0;    // GetPortNames() no longer lists the open port
        private string _lastTxError = "(none)";
        private readonly object _diagLock = new object();
        // Log file lives next to the built .exe (…\bin\Debug\net8.0-windows\wpf_tx_diag.log).
        private static readonly string _diagLogPath =
            System.IO.Path.Combine(AppContext.BaseDirectory, "wpf_tx_diag.log");
        // --------------------------------------------------------------------------------

        public MainWindow()
        {
            InitializeComponent();

            // Açılışta bilgisayardaki tüm COM portlarını tarayıp ComboBox'a dolduruyoruz.
            LoadAvailablePorts();

            // Clear old unsafe design-time items and populate with Arduino-compatible intervals
            CmbLcdYenileme.Items.Clear();
            int[] safeIntervals = { 1000, 1500, 2000, 3000 };
            foreach (int ms in safeIntervals)
            {
                CmbLcdYenileme.Items.Add(new ComboBoxItem { Content = $"{ms} ms" });
            }
            CmbLcdYenileme.SelectedIndex = 1; // Default to 1500 ms as the baseline
        }

        // Standart "X" kapatma butonu dahil, pencere her kapanışında portu güvenle bırakır.
        protected override void OnClosing(System.ComponentModel.CancelEventArgs e)
        {
            _intentionalDisconnect = true; // Çıkışta hata yolunu sustur
            StopHeartbeat();
            CloseSerialPortSafely();
            base.OnClosing(e);
            Environment.Exit(0); // Instantly terminate all dangling background operations and release file locks
        }

        // Heartbeat'i tek noktadan, güvenle durdur (yalnızca UI thread'inden çağrılmalı).
        private void StopHeartbeat()
        {
            var t = _heartbeatTimer;
            if (t != null)
            {
                t.Stop();
                _heartbeatTimer = null;
            }
        }

        // Portu işletim sistemi kilidine takılmadan, UI'ı DONDURMADAN güvenle kapatıp serbest bırakır.
        private void CloseSerialPortSafely()
        {
            // K3: portu atomik olarak ayır. Bu andan sonra DataReceived/ErrorReceived snapshot'ları null görür.
            SerialPort? port = Interlocked.Exchange(ref _serialPort, null);
            if (port == null) return;

            port.DataReceived  -= SerialPort_DataReceived;
            port.ErrorReceived -= SerialPort_ErrorReceived;

            // K2: kapatma/serbest bırakma ARKA PLAN thread'inde — wedge olmuş bir USB sürücüsü UI'ı asla dondurmasın.
            Task.Run(() =>
            {
                try { if (port.IsOpen) { port.DiscardInBuffer(); port.DiscardOutBuffer(); } } catch { }
                try { port.Close();   } catch { }
                try { port.Dispose(); } catch { }
            });
        }

        // ==============================================================================
        // ─── DİNAMİK COM PORT YÖNETİMİ ───
        // ==============================================================================

        // Sistemdeki COM portlarını tarar. Port yoksa yer tutucu gösterir ve bağlanmayı kilitler.
        private void LoadAvailablePorts()
        {
            CmbSerialPorts.Items.Clear();
            string[] ports = SerialPort.GetPortNames();

            if (ports.Length == 0)
            {
                // Hiç cihaz takılı değil: yer tutucu ekle, seç ve CONNECT'i devre dışı bırak.
                CmbSerialPorts.Items.Add("PORT BULUNAMADI");
                CmbSerialPorts.SelectedIndex = 0;
                BtnConnect.IsEnabled = false;
            }
            else
            {
                // Bulunan tüm portları listeye doldur, ilkini seç ve CONNECT'i aç.
                foreach (string port in ports)
                    CmbSerialPorts.Items.Add(port);
                CmbSerialPorts.SelectedIndex = 0;
                BtnConnect.IsEnabled = true;
            }
        }

        private async void BtnConnect_Click(object sender, RoutedEventArgs e)
        {
            // BAĞLIYSA: Portu güvenle kapat, kaynakları serbest bırak ve butonu eski haline döndür.
            if (_serialPort != null && _serialPort.IsOpen)
            {
                _intentionalDisconnect = true; // Flag clean teardown so the RX worker's catch stays silent
                StopHeartbeat();
                _globalTxCount = 0; // Clear rolling counter for the next fresh connection session
                CloseSerialPortSafely(); // unsubscribe + arka plan kapatma + null'lama hepsi içeride
                BtnConnect.Content = "CONNECT";
                BtnConnect.BorderBrush = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(0x66, 0xFC, 0xF1));
                BtnConnect.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(0x66, 0xFC, 0xF1));
                ToggleHardwareControls(false);
                return;
            }

            // BAĞLI DEĞİLSE: Seçili port var mı kontrol et.
            if (CmbSerialPorts.SelectedItem == null)
            {
                MessageBox.Show("Bağlanılacak bir COM portu seçin!", "Uyarı", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            try
            {
                _intentionalDisconnect = false; // Fresh session: re-arm the error path
                _serialPort = new SerialPort(CmbSerialPorts.SelectedItem.ToString(), 115200);
                _serialPort.WriteTimeout = 500;
                _serialPort.ReadTimeout = 500;

                // ── CANDIDATE FIX (Phase 1) for "[TX ERROR] ... write failed/timeout" ──
                // Many CH340/CP210x/clone USB-serial bridges (and the FTDI used on Uno
                // clones) will NOT pass host→device bytes until DTR (and often RTS) are
                // asserted; with the .NET defaults (both false) port.Write() can block and
                // throw TimeoutException after WriteTimeout. Asserting them is harmless —
                // it causes at most a single auto-reset on a genuine Uno at connect time.
                _serialPort.Handshake = Handshake.None;
                _serialPort.DtrEnable = true;
                _serialPort.RtsEnable = true;

                _serialPort.Open();
                lock (_bufferLock)
                {
                    _rxBuffer.Clear(); // Secure new session initialization
                }

                // Reset TX counters for the new session and stamp the log file.
                _txAttempted = _txSucceeded = _txExceptions = _txPortLost = 0;
                _lastTxError = "(none)";
                DiagLog($"==== SESSION OPEN {CmbSerialPorts.SelectedItem} @115200 " +
                        $"DTR=on RTS=on WriteTimeout=500ms ====");

                // The Arduino Uno auto-resets when the port opens (DTR toggles) and needs
                // ~1.5s to run its bootloader. Sending before that = bytes lost mid-reset,
                // which surfaces as spurious TX errors / a "dead" link. Wait it out, and
                // only start listening + the heartbeat AFTER the board is awake.
                BtnConnect.IsEnabled = false; // block a second click during the wait
                if (TxtStatusLog != null)
                {
                    TxtStatusLog.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(69, 162, 158));
                    TxtStatusLog.Text = "BAĞLANIYOR... (Arduino reset bekleniyor)";
                }
                await Task.Delay(1800);

                // The user may have hit DISCONNECT / closed the window during the wait.
                SerialPort? p = _serialPort;
                if (p == null || !p.IsOpen) { BtnConnect.IsEnabled = true; return; }

                try { p.DiscardInBuffer(); } catch { } // drop boot-time noise before we listen
                p.DataReceived += SerialPort_DataReceived;
                p.ErrorReceived += SerialPort_ErrorReceived; // K1: surprise removal'ı iç event thread'inden yakala

                // Initialize Keep-Alive Heartbeat Timer (Every 2 seconds)
                _heartbeatTimer = new System.Windows.Threading.DispatcherTimer();
                _heartbeatTimer.Interval = TimeSpan.FromSeconds(2);
                _heartbeatTimer.Tick += (s, args) =>
                {
                    if (_serialPort != null && _serialPort.IsOpen)
                    {
                        SendPacketToHardware(0x00, 0, new byte[0], true);
                    }
                };
                _heartbeatTimer.Start();

                // Bağlantı başarılı: Butonu DISCONNECT'e çevir, rengini sönük griye al.
                BtnConnect.Content = "DISCONNECT";
                BtnConnect.BorderBrush = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(0x8A, 0x8D, 0x91));
                BtnConnect.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(0x8A, 0x8D, 0x91));
                BtnConnect.IsEnabled = true;
                ToggleHardwareControls(true);

                if (TxtStatusLog != null)
                {
                    TxtStatusLog.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(69, 162, 158));
                    TxtStatusLog.Text = "CONNECTED";
                }
                DiagLog("PORT OPEN SUCCESS — CONNECTED");
            }
            catch (Exception ex)
            {
                _serialPort = null;
                BtnConnect.IsEnabled = true;
                ToggleHardwareControls(false);

                // Surface the EXACT root cause — these point at very different problems.
                string detail =
                    ex is UnauthorizedAccessException ? "Port baska bir uygulama tarafindan kullaniliyor / mesgul (UnauthorizedAccess)." :
                    ex is TimeoutException            ? "Yazma zaman asimi (TimeoutException)." :
                    ex is IOException                 ? "Cihaz/port hatasi - kablo veya surucu sorunu (IOException)." :
                    ex.Message;
                DiagLog($"PORT OPEN FAIL {ex.GetType().Name}: {ex.Message}");
                if (TxtStatusLog != null)
                {
                    TxtStatusLog.Foreground = System.Windows.Media.Brushes.Red;
                    TxtStatusLog.Text = "BAĞLANTI HATASI: " + detail;
                }
                MessageBox.Show("Porta bağlanılamadı: " + detail, "Bağlantı Hatası", MessageBoxButton.OK, MessageBoxImage.Error);
            }
        }

        // Donanıma bağlı tüm kontrolleri toplu olarak aç/kapat (bağlantı kilidi).
        private void ToggleHardwareControls(bool isEnabled)
        {
            BtnEkraniTemizle.IsEnabled = isEnabled;
            BtnLcdOnizleme.IsEnabled = isEnabled;
            BtnCheckStatus.IsEnabled = isEnabled;
            BtnInterrupt.IsEnabled = isEnabled;
            BtnGonder.IsEnabled = false; // Always locked until Parse Data (BtnDuzenle) is clicked
            BtnFotoGonder.IsEnabled = isEnabled;
            CmbLcdYenileme.IsEnabled = isEnabled;
            RdoIsikAcik.IsEnabled = isEnabled;
            RdoIsikKapali.IsEnabled = isEnabled;
            ChkPanel1.IsEnabled = isEnabled;
            // ChkPanel2/3/4 prototip aşamasında kalıcı kilitli (fiziksel modül yok); kasıtlı dışarıda.
        }

        // ==============================================================================
        // ─── ÇEKİRDEK HABERLEŞME FONKSİYONU (32 BYTE RF PAKETLEYİCİ) ───
        // Tüm butonlar, veriyi USB'den Pico'ya göndermeden önce bu fonksiyondan geçirir.
        // Bu fonksiyon veriyi alır, 32 byte'a sabitler ve hata kontrolü (XOR) ekler.
        // ==============================================================================
        private byte[] CreateRFFrame(byte commandType, byte sequenceNum, byte[] payloadData, bool isLastPacket)
        {
            // nRF24L01 donanımının maksimum paket boyutu 32 byte'tır. Diziyi sabitleriz.
            byte[] frame = new byte[32];

            // BYTE 0: BAŞLANGIÇ KARAKTERİ
            // Havadan gelen parazitleri ayıklamak ve Pico'ya "yeni paket başlıyor" demek için.
            frame[0] = (byte)'<';

            // BYTE 1: KOMUT TİPİ
            // Alıcı Pico, bu byte'a bakarak gelen veriyi ne yapacağına karar verir.
            // 0x01: Metin yazdır | 0x02: Fotoğraf aç | 0x03: Ekranı temizle | 0xFF: Sistemi durdur
            frame[1] = commandType;

            // BYTE 2: PAKET SIRA NUMARASI
            // Uzun bir metin 3 pakete bölünmüşse (0, 1, 2 şeklinde), parçaları sıraya koymak için.
            frame[2] = sequenceNum;

            // BYTE 3 ile 29 ARASI: ASIL VERİ (PAYLOAD)
            // Başlık ve bitişlere yer ayırdığımız için asıl verimize maksimum 27 byte kalır.
            // Gelen veri ne kadarsa (maks 27) paketimizin 3. indeksinden itibaren içine kopyalarız.
            int payloadLength = Math.Min(payloadData.Length, 26);
            Array.Copy(payloadData, 0, frame, 3, payloadLength);

            // BYTE 29: Rolling 8-bit global TX counter (freed by shrinking payload 27→26).
            frame[29] = _globalTxCount++;

            // BYTE 30: HATA KONTROLÜ (XOR CHECKSUM - LRC)
            // Verinin havada (radyo frekansında) bozulup bozulmadığını anlama yöntemimiz.
            // 1. byte'tan (komut) 29. byte'a kadar olan tüm verileri XOR (^) işlemine sokarız.
            // Pico bu paketi aldığında aynı işlemi kendi yapar, sonuçlar eşleşmezse paketi çöpe atar.
            byte checksum = 0;
            for (int i = 1; i < 30; i++)
            {
                checksum ^= frame[i];
            }
            frame[30] = checksum;

            // BYTE 31: BİTİŞ KARAKTERİ
            // Eğer paket uzun bir cümlenin son parçasıysa '$' koyarız (Pico ekrana basmayı tetikler).
            // Eğer cümlenin devamı başka paketlerle gelecekse '>' koyarız.
            frame[31] = isLastPacket ? (byte)'$' : (byte)'>';

            return frame;
        }

        // ==============================================================================
        // ─── MERKEZİ DONANIM GÖNDERİM METODU (TX + HEX LOG) ───
        // Tüm butonlar paketlerini bu tek noktadan geçirir: 32 byte üret, porta yaz, logla.
        // ==============================================================================
        // Appends a timestamped line to wpf_tx_diag.log. Thread-safe and must never throw
        // (diagnostics may run on the UI thread, the heartbeat, or the RX ThreadPool worker).
        private void DiagLog(string line)
        {
            try
            {
                lock (_diagLock)
                    System.IO.File.AppendAllText(_diagLogPath,
                        $"{DateTime.Now:yyyy-MM-dd HH:mm:ss.fff}  {line}{Environment.NewLine}");
            }
            catch { /* never let logging crash the app */ }
        }

        private void SendPacketToHardware(byte commandType, byte sequenceNum, byte[] payload, bool isLastPacket)
        {
            byte[] frame = CreateRFFrame(commandType, sequenceNum, payload, isLastPacket);
            string log;
            bool txOk = false;

            // K2: _serialPort'u yerel değişkene snapshot'la. DataReceived (ThreadPool) bu metot
            // ortasında portu null'a çekerse, aşağıdaki erişimler try DIŞINDA NRE atıp çökmesin.
            SerialPort? port = _serialPort;

            // Port düşme kontrolü: gönderim öncesi donanımın hâlâ sistemde olup olmadığını doğrula.
            bool portStillPresent = port != null &&
                                    SerialPort.GetPortNames().Contains(port.PortName);

            System.Threading.Interlocked.Increment(ref _txAttempted);

            if (port != null && portStillPresent && port.IsOpen)
            {
                try
                {
                    port.Write(frame, 0, frame.Length);
                    System.Threading.Interlocked.Increment(ref _txSucceeded);
                    txOk = true;
                    // 32 byte'lık çerçeveyi okunabilir boşluklu HEX dizisine çeviririz (3C 01 00 ... 24).
                    string hexString = BitConverter.ToString(frame).Replace('-', ' ');
                    log = $"[TX -> COM] CMD: 0x{commandType:X2} | FRAME: {hexString}";
                    // File-log every payload TX; skip the 2s 0x00 heartbeat so the log stays readable.
                    if (commandType != 0x00)
                        DiagLog($"TX OK   CMD=0x{commandType:X2} seq={sequenceNum} last={isLastPacket} | {hexString}");
                }
                catch (Exception ex)
                {
                    // Kablo aniden çekilirse uygulama çökmesin; hatayı UI thread'inde logla.
                    // Capture the EXACT exception type — TimeoutException vs IOException vs
                    // UnauthorizedAccessException point at very different root causes.
                    System.Threading.Interlocked.Increment(ref _txExceptions);
                    _lastTxError = $"{ex.GetType().Name}: {ex.Message}";
                    log = $"[TX ERROR] CMD 0x{commandType:X2} {_lastTxError} " +
                          $"(att={_txAttempted} ok={_txSucceeded} exc={_txExceptions} lost={_txPortLost})";
                    DiagLog($"TX FAIL CMD=0x{commandType:X2} seq={sequenceNum} | {_lastTxError} | WriteTimeout={port?.WriteTimeout}ms");
                }
            }
            else if (!portStillPresent)
            {
                System.Threading.Interlocked.Increment(ref _txPortLost);
                _lastTxError = "PORT LOST (GetPortNames no longer lists the open port)";
                log = $"[PORT LOST] CMD 0x{commandType:X2} skipped, device removed " +
                      $"(att={_txAttempted} ok={_txSucceeded} exc={_txExceptions} lost={_txPortLost})";
                DiagLog($"PORT LOST CMD=0x{commandType:X2} portName={port?.PortName ?? "null"}");
            }
            else
            {
                _lastTxError = "OFFLINE (port closed)";
                log = $"[OFFLINE] Attempted CMD 0x{commandType:X2} but port is closed.";
                DiagLog($"OFFLINE CMD=0x{commandType:X2}");
            }

            // A successful 2s heartbeat (0x00) must NOT overwrite a visible TX error with a
            // benign "[TX -> COM] CMD: 0x00" line. Show heartbeats only when they FAIL.
            bool suppress = (commandType == 0x00 && txOk);
            // TxtStatusLog, InitializeComponent sırasında tetiklenen olaylarda henüz oluşmamış olabilir.
            if (TxtStatusLog != null && !suppress)
                Dispatcher.Invoke(() => TxtStatusLog.Text = log);
        }

        // ==============================================================================
        // ─── ÇİFT YÖNLÜ HABERLEŞME (DURUM SORGULAMA / RX DİNLEYİCİ) ───
        // ==============================================================================

        // Komut 0x00: Donanım durum sorgusu gönderir. Cevap SerialPort_DataReceived'da yakalanır.
        private void BtnCheckStatus_Click(object sender, RoutedEventArgs e)
        {
            SendPacketToHardware(0x09, 0, new byte[0], true);
            if (TxtStatusLog != null)
                TxtStatusLog.Text = "[TX -> PICO] Running deep self-test...";
        }

        // Pico'dan gelen baytları dinler. Veri parçalı gelebildiği için tamponda biriktirir;
        // '<' başlangıç + XOR checksum + geçerli bitiş baytı ile 32 byte'lık çerçeveyi ayıklar.
        private void SerialPort_DataReceived(object sender, SerialDataReceivedEventArgs e)
        {
            // K3: yerel snapshot. Eşzamanlı teardown _serialPort'u null yaparsa NRE ile çökmek yerine
            // geçerli referansla devam eder; dispose sonrası erişim catch'e düşer.
            SerialPort? port = _serialPort;
            if (port == null) return;

            try
            {
                if (!port.IsOpen) return;

                // K4: porttan okuma LOCK DIŞINDA. Bloklayan I/O artık _bufferLock altında tutulmuyor.
                int available = port.BytesToRead;
                if (available <= 0) return;

                byte[] chunk = new byte[available];
                int read = port.Read(chunk, 0, available);

                // Lock'u sadece _rxBuffer mutasyonu + frame ayıklama için daralt; UI işlemini lock DIŞINDA yap.
                var validFrames = new List<byte[]>();

                lock (_bufferLock)
                {
                    // Gelen tüm baytları parça-tamponuna O(1) enqueue ile ekle.
                    for (int i = 0; i < read; i++) _rxBuffer.Enqueue(chunk[i]);

                    // Process as long as a full 32-byte RF frame is available
                    while (_rxBuffer.Count >= 32)
                    {
                        // Fast O(1) Alignment Check: If the head byte is not the '<' header, discard it instantly
                        if (_rxBuffer.Peek() != (byte)'<')
                        {
                            _rxBuffer.Dequeue(); // Constant time ejection, no memory shifting
                            continue;
                        }

                        // Snapshot the first 32 bytes via direct LINQ streaming — avoids copying the whole queue.
                        byte[] frameCheck = _rxBuffer.Take(32).ToArray();

                        // Verify the footer boundary '$' at frameCheck[31]
                        if (frameCheck[31] != (byte)'$')
                        {
                            // Invalid frame framing: Eject only the corrupted '<' header to re-sync downstream data
                            _rxBuffer.Dequeue();
                            continue;
                        }

                        // XOR checksum across bytes 1..29 (matches CreateRFFrame and Pico calcChecksum convention).
                        byte calculatedXor = 0;
                        for (int i = 1; i < 30; i++)
                        {
                            calculatedXor ^= frameCheck[i];
                        }

                        // Validate checksum against frameCheck[30]
                        if (calculatedXor != frameCheck[30])
                        {
                            // Checksum failure: Corrupted radio frame. Eject the '<' header and keep searching
                            _rxBuffer.Dequeue();
                            continue;
                        }

                        // ─── VALID FRAME CONFIRMED ───
                        // Drain the exactly 32 validated bytes completely out of our working global queue
                        for (int i = 0; i < 32; i++) _rxBuffer.Dequeue();

                        // Sadece tampondan ayıkla; UI gönderimi lock dışında yapılacak
                        validFrames.Add(frameCheck);
                    }
                }

                // Route the validated frames to the dispatch/UI logic OUTSIDE the lock
                foreach (var frame in validFrames)
                {
                    ProcessValidRadioFrame(frame);
                }
            }
            catch (Exception ex)
            {
                HandlePortFailure(ex);
            }
        }

        // K1: seri donanım hatası — surprise removal'da port'un iç event thread'inde tetiklenir.
        private void SerialPort_ErrorReceived(object sender, SerialErrorReceivedEventArgs e)
        {
            HandlePortFailure(new IOException($"Seri port donanım hatası: {e.EventType}"));
        }

        // Tüm RX/port hata yollarının tek, çökmeye dayanıklı çıkışı.
        private void HandlePortFailure(Exception ex)
        {
            if (_intentionalDisconnect) return; // temiz manuel disconnect — sessiz kal

            CloseSerialPortSafely(); // arka plan kapatma + portu atomik null'lama (K2/K3)

            Dispatcher.BeginInvoke(new Action(() =>
            {
                StopHeartbeat();

                if (TxtStatusLog != null)
                {
                    TxtStatusLog.Text = $"BAĞLANTI KOPARILDI: {ex.Message}";
                    TxtStatusLog.Foreground = System.Windows.Media.Brushes.Red;
                }

                // Flip connection-dependent UI back to safe default states
                BtnConnect.Content = "CONNECT";
                BtnConnect.BorderBrush = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(0x66, 0xFC, 0xF1));
                BtnConnect.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(0x66, 0xFC, 0xF1));
                ToggleHardwareControls(false);
            }));
        }

        // ==============================================================================
        // ─── VALID FRAME DISPATCHER (extracted from parser for clarity) ───
        // ==============================================================================
        private void ProcessValidRadioFrame(byte[] frame)
        {
            // Komut 0x00: Donanım Durum Cevabı.
            if (frame[1] == 0x00)
            {
                byte picoStatus = frame[2];   // 0x01 = OK
                byte rfLinkStatus = frame[3]; // 0x01 = Linked, 0x00 = No Signal
                byte retries = frame[4];      // RF auto-retry count (ARC)

                // Olay arka plan iş parçacığında tetiklenir; UI'ı non-blocking BeginInvoke ile güncelle.
                Dispatcher.BeginInvoke(new Action(() =>
                {
                    TxtStatusLog.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(69, 162, 158));
                    TxtStatusLog.Text =
                        $"[RX <- PICO] STATUS RECEIVED // Pico Health: {(picoStatus == 1 ? "OK" : "ERR")} | RF Link: {(rfLinkStatus == 1 ? "CONNECTED" : "DISCONNECTED")} | Retries: {retries}";
                }));
            }
            // Komut 0x09: Derin Oto-Test (Self-Test) cevabı.
            else if (frame[1] == 0x09)
            {
                bool dhtOk = frame[2] == 0x01; // DHT11 sıcaklık/nem sensörü
                bool mq5Ok = frame[3] == 0x01; // MQ5 gaz sensörü

                Dispatcher.BeginInvoke(new Action(() =>
                {
                    string report =
                        $"DHT11 (Sicaklik/Nem): {(dhtOk ? "ÇALIŞIYOR ✓" : "ARIZALI ✗")}\n" +
                        $"MQ5 (Gaz):            {(mq5Ok ? "ÇALIŞIYOR ✓" : "ARIZALI / KOPUK ✗")}";

                    TxtStatusLog.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(69, 162, 158));
                    TxtStatusLog.Text = $"[RX <- PICO] SELF-TEST // DHT: {(dhtOk ? "OK" : "FAIL")} | MQ5: {(mq5Ok ? "OK" : "FAIL")}";

                    MessageBox.Show(report, "Sistem Testi",
                        MessageBoxButton.OK,
                        (dhtOk && mq5Ok) ? MessageBoxImage.Information : MessageBoxImage.Warning);
                }));
            }
            // Komut 0x07: Disaster Relief Uplink (Pico Nextion b0/b1/b2 buttons).
            // frame[3] multiplexes the request type: 0x01 Sağlık, 0x02 Kurtarma, 0x03 Erzak.
            else if (frame[1] == 0x07)
            {
                // Debounce Filter: Ignore duplicate frames from the 4x RF burst if received within 2 seconds
                if ((DateTime.Now - _lastEmergencyTime).TotalSeconds < 2)
                {
                    return; // Silent discard of redundant burst artifacts
                }

                _lastEmergencyTime = DateTime.Now;

                // Decode the multiplexed relief request type
                byte requestType = frame[3];
                string alertMessage = "Osmangazi bölgesinden bilinmeyen bir yardım talebi alındı!";
                string msgTitle = "Saha Yardım Talebi";

                if (requestType == 0x01)
                {
                    alertMessage = "Osmangazi bölgesine sağlık ekibi isteniyor.";
                    msgTitle = "SAĞLIK EKİBİ TALEBİ";
                }
                else if (requestType == 0x02)
                {
                    alertMessage = "Osmangazi bölgesine kurtarma ekibi isteniyor.";
                    msgTitle = "KURTARMA EKİBİ TALEBİ";
                }
                else if (requestType == 0x03)
                {
                    alertMessage = "Osmangazi bölgesine erzak yardımı isteniyor.";
                    msgTitle = "ERZAK YARDIMI TALEBİ";
                }

                // Schedule the async fire-and-forget UI layout rendering without holding _bufferLock
                Dispatcher.BeginInvoke(new Action(() =>
                {
                    TxtStatusLog.Text = $"[RX <- PICO] *** AFET YARDIM TALEBİ *** {alertMessage} // {DateTime.Now:HH:mm:ss}";
                    MessageBox.Show(alertMessage, msgTitle, MessageBoxButton.OK, MessageBoxImage.Warning);
                }));
            }
            // Komut 0x08: Tehlikeli Gaz Alarmı (MQ5 raw > 1000 uplink).
            else if (frame[1] == 0x08)
            {
                // 3-second debounce filter to collapse the 4x burst and throttle repetitive 1s triggers
                if ((DateTime.Now - _lastGasAlarmTime).TotalSeconds < 3.0) return;
                _lastGasAlarmTime = DateTime.Now;

                // frame[3..4] = ESTIMATED ppm computed on the Pico (MQ-5 is not lab-calibrated).
                int gasPpm = (frame[3] << 8) | frame[4];
                Dispatcher.BeginInvoke(new Action(() =>
                {
                    TxtStatusLog.Text = $"🚨🚨 TEHLİKELİ GAZ SEVİYESİ! (tahmini ~{gasPpm} ppm) // {DateTime.Now:HH:mm:ss}";
                    TxtStatusLog.Foreground = System.Windows.Media.Brushes.Red;
                    System.Media.SystemSounds.Hand.Play(); // Trigger OS Alert Sound
                }));
            }
        }

        // ==============================================================================
        // ─── SOL KOLON (DISPLAY PARAMS) BUTON İŞLEMLERİ ───
        // ==============================================================================
        private void BtnEkraniTemizle_Click(object sender, RoutedEventArgs e)
        {
            // Komut 0x03: Ekranı Temizle. Payload boş, tek paket olarak gönderilir.
            SendPacketToHardware(0x03, 0, new byte[0], true);
            MessageBox.Show("Ekran temizleme (0x03) komutu gönderildi.");
        }

        private void BtnLcdOnizleme_Click(object sender, RoutedEventArgs e)
        {
            MessageBox.Show("RGB565 önizleme başlatıldı.");
        }

        private void BtnKapat_Click(object sender, RoutedEventArgs e)
        {
            _intentionalDisconnect = true;
            StopHeartbeat();
            CloseSerialPortSafely();
            Application.Current.Shutdown();
        }

        // ==============================================================================
        // ─── ORTA KOLON (LINK & HARDWARE) İŞLEMLERİ ───
        // ==============================================================================
        private void BtnInterrupt_Click(object sender, RoutedEventArgs e)
        {
            // Komut 0xFF: Acil Durdurma / Interrupt. Payload yok, tek paket.
            SendPacketToHardware(0xFF, 0, new byte[0], true);
            MessageBox.Show("Acil Durdurma (0xFF) sinyali gönderildi!", "INTERRUPT", MessageBoxButton.OK, MessageBoxImage.Warning);
        }

        // ==============================================================================
        // ─── İNTERAKTİF KONTROL OLAYLARI (ANLIK DURUM SENKRONİZASYONU) ───
        // ==============================================================================

        // Komut 0x04: Arka Işık Kontrolü. Payload tek byte: 0x01 açık, 0x00 kapalı.
        private void RadioIsik_Checked(object sender, RoutedEventArgs e)
        {
            byte state = (RdoIsikAcik.IsChecked == true) ? (byte)0x01 : (byte)0x00;
            SendPacketToHardware(0x04, 0, new byte[] { state }, true);
        }

        // Komut 0x05: Yenileme Hızı. Payload 2 byte uint16 (Big-Endian: yüksek byte, düşük byte).
        private void CmbLcdYenileme_SelectionChanged(object sender, SelectionChangedEventArgs e)
        {
            // Arayüz daha tam yüklenmediyse veya seçim boşsa hiçbir şey yapma.
            if (!(sender is ComboBox cmb) || !(cmb.SelectedItem is ComboBoxItem item)) return;

            // "500 ms" -> 500: içeriğin ilk kelimesini ayıklayıp sayıya çeviririz.
            string content = item.Content?.ToString() ?? string.Empty;
            if (!ushort.TryParse(content.Split(' ')[0], out ushort ms)) return;

            byte[] payload = new byte[] { (byte)(ms >> 8), (byte)(ms & 0xFF) };
            SendPacketToHardware(0x05, 0, payload, true);
        }

        // Komut 0x06: Aktif Modül Maskesi. Payload tek byte: Bit0..Bit3 = Modül 1..4.
        private void ChkPanel_Changed(object sender, RoutedEventArgs e)
        {
            // Arayüz tam oluşmadan tetiklenmeye karşı koruma.
            if (ChkPanel1 == null || ChkPanel2 == null || ChkPanel3 == null || ChkPanel4 == null) return;

            byte mask = 0;
            if (ChkPanel1.IsChecked == true) mask |= 1 << 0;
            if (ChkPanel2.IsChecked == true) mask |= 1 << 1;
            if (ChkPanel3.IsChecked == true) mask |= 1 << 2;
            if (ChkPanel4.IsChecked == true) mask |= 1 << 3;

            SendPacketToHardware(0x06, 0, new byte[] { mask }, true);
        }

        // ==============================================================================
        // ─── SAĞ KOLON (SEKME 1: METİN TERMİNALİ) İŞLEMLERİ ───
        // ==============================================================================
        // Nextion ekranlarının standart fontları Türkçe karakterleri bozarak (Çince gibi) gösterir.
        // Bu yüzden gönderimden önce tüm Türkçe karakterleri İngilizce eşdeğerlerine çeviririz.
        // Trim() ile cümlenin başındaki ve sonundaki gereksiz boşlukları sileriz.
        private string FormatForNextion(string rawMessage)
        {
            if (string.IsNullOrEmpty(rawMessage)) return "";

            int chunkSize = 32;
            System.Text.StringBuilder formattedMessage = new System.Text.StringBuilder();

            // Metni satır satır ayır (kullanıcının Enter'larını yakala)
            string[] lines = rawMessage.Split(new[] { "\r\n", "\r", "\n" }, System.StringSplitOptions.None);

            foreach (string line in lines)
            {
                if (string.IsNullOrEmpty(line))
                {
                    // Boş satır için tam bir satır atlayacak kadar (32 adet) boşluk ekle
                    formattedMessage.AppendLine(new string(' ', chunkSize));
                    continue;
                }

                // Satırı kendi içinde 32'lik parçalara böl
                for (int i = 0; i < line.Length; i += chunkSize)
                {
                    if (i + chunkSize >= line.Length)
                    {
                        // Son parça: Kalan kısmı al ve 32 karaktere tamamlayacak kadar sağdan boşluk ekle (PadRight)
                        string remainder = line.Substring(i);
                        formattedMessage.AppendLine(remainder.PadRight(chunkSize, ' '));
                    }
                    else
                    {
                        // Tam 32 karakterlik parça
                        formattedMessage.AppendLine(line.Substring(i, chunkSize));
                    }
                }
            }

            return formattedMessage.ToString();
        }

        private string CleanTurkishCharacters(string input)
        {
            return input.Trim()
                .Replace("ş", "s").Replace("Ş", "S")
                .Replace("ğ", "g").Replace("Ğ", "G")
                .Replace("ç", "c").Replace("Ç", "C")
                .Replace("ı", "i").Replace("İ", "I")
                .Replace("ö", "o").Replace("Ö", "O")
                .Replace("ü", "u").Replace("Ü", "U");
        }

        private void BtnDuzenle_Click(object sender, RoutedEventArgs e)
        {
            if (string.IsNullOrWhiteSpace(TxtMesaj.Text)) return;

            // Clean Turkish characters and trim, then hard-wrap at 32 chars to mirror the Nextion screen
            TxtMesaj.Text = FormatForNextion(CleanTurkishCharacters(TxtMesaj.Text));

            // Instantly unlock Transmit Payload button
            BtnGonder.IsEnabled = true;
        }

        private async void BtnGonder_Click(object sender, RoutedEventArgs e)
        {
            string mesaj = TxtMesaj.Text;
            if (string.IsNullOrWhiteSpace(mesaj))
            {
                MessageBox.Show("Gönderilecek mesaj boş! Önce Parse Data butonuna basın.", "Uyarı", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            try
            {
                // The text was ALREADY formatted/wrapped by Parse Data (BtnDuzenle). Do NOT run
                // FormatForNextion again — re-formatting re-pads the text and turns the trailing
                // newline into an extra all-spaces scroller row (that was the "extra blank line"
                // bug). Here we only sanitize and send.
                string sanitizedText = mesaj.Replace("\"", "'").Replace("\\", "/");
                // Satır ayırıcıları at (Pico'nun 32'lik scroller'ı kendi satırlandırmasını yapar).
                sanitizedText = sanitizedText.Replace("\r", "").Replace("\n", "");
                sanitizedText = new string(sanitizedText.Where(c => (byte)c != 0xFF).ToArray());
                // Trim trailing padding so a short message (e.g. "TEST") is ONE compact frame with
                // no blank rows after it. Interior alignment of multi-line text is preserved.
                sanitizedText = sanitizedText.TrimEnd();

                byte[] mesajBytes = System.Text.Encoding.ASCII.GetBytes(sanitizedText);
                int totalBytes = mesajBytes.Length;
                byte sequenceNum = 0;

                if (totalBytes == 0)
                {
                    if (TxtStatusLog != null) TxtStatusLog.Text = "Gönderilecek içerik yok (boş mesaj).";
                    return;
                }

                // Snapshot error counters so we can report THIS send's exact outcome.
                long excBefore = _txExceptions, lostBefore = _txPortLost;

                for (int i = 0; i < totalBytes; i += 26)
                {
                    int currentChunkSize = Math.Min(26, totalBytes - i);
                    byte[] chunk = new byte[currentChunkSize];
                    Array.Copy(mesajBytes, i, chunk, 0, currentChunkSize);

                    if (_serialPort == null || !_serialPort.IsOpen)
                        throw new InvalidOperationException("Seri port bağlantısı gönderim esnasında kesildi!");

                    SendPacketToHardware(0x01, sequenceNum, chunk, (i + currentChunkSize) >= totalBytes);
                    await Task.Delay(15);
                    sequenceNum++;
                }

                bool allOk = (_txExceptions == excBefore) && (_txPortLost == lostBefore);
                // One roll-up line per message so the outcome is easy to read back from the log.
                DiagLog($"TEXT SEND DONE bytes={totalBytes} packets={sequenceNum} | " +
                        $"att={_txAttempted} ok={_txSucceeded} exc={_txExceptions} lost={_txPortLost} | lastErr={_lastTxError}");
                if (TxtStatusLog != null)
                {
                    if (allOk)
                    {
                        TxtStatusLog.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(69, 162, 158));
                        TxtStatusLog.Text = $"TX OK: {sequenceNum} frames ({totalBytes} byte)";
                    }
                    else
                    {
                        TxtStatusLog.Foreground = System.Windows.Media.Brushes.Red;
                        TxtStatusLog.Text = $"TX FAIL: {sequenceNum} frame denendi | exc={_txExceptions} lost={_txPortLost} | son hata: {_lastTxError}";
                    }
                }
            }
            catch (Exception ex)
            {
                MessageBox.Show($"Metin gönderilirken donanım hatası oluştu: {ex.Message}", "Bağlantı Hatası", MessageBoxButton.OK, MessageBoxImage.Error);
                if (TxtStatusLog != null) TxtStatusLog.Text = $"[HATA] Gönderim yarıda kesildi: {ex.Message}";
            }
            finally
            {
                BtnGonder.IsEnabled = false;
            }
        }

        // ==============================================================================
        // ─── SAĞ KOLON (SEKME 2: FOTOĞRAF TETİKLEME) İŞLEMLERİ ───
        // Dev fotoğrafları kablosuz yollamak yerine, resimleri SD kart ile Nextion'a atıp,
        // C# üzerinden sadece o resmin Nextion içindeki ID'sini gönderiyoruz (Milisaniyelik işlem).
        // ==============================================================================
        private void BtnFotoSec_Click(object sender, RoutedEventArgs e)
        {
            OpenFileDialog openFileDialog = new OpenFileDialog();
            openFileDialog.Filter = "Resim Dosyaları (*.jpg;*.jpeg;*.png)|*.jpg;*.jpeg;*.png";
            openFileDialog.Title = "Nextion ID'sine Göre Resim Seç (Örn: 5.jpg)";

            if (openFileDialog.ShowDialog() == true)
            {
                try
                {
                    // Seçilen dosyanın sadece ismini alır (Örn: "C:\Resimler\5.jpg" içinden sadece "5" rakamını çeker)
                    string dosyaAdi = Path.GetFileNameWithoutExtension(openFileDialog.FileName);

                    // Eğer dosya adı bir rakamsa (1, 2, 12 gibi), bunu byte formatına çevirir ve _secilenFotoId değişkenine yazar.
                    if (byte.TryParse(dosyaAdi, out byte picId))
                    {
                        _secilenFotoId = picId;

                        // Resmi arayüzde önizleme olarak gösterir (OnLoad => OS dosya kilidini anında bırakır)
                        BitmapImage bitmap = new BitmapImage();
                        bitmap.BeginInit();
                        bitmap.UriSource = new Uri(openFileDialog.FileName);
                        bitmap.CacheOption = BitmapCacheOption.OnLoad; // Releases the file lock instantly
                        bitmap.EndInit();
                        ImgPreview.Source = bitmap;
                        TxtImgPlaceholder.Text = $"SEÇİLEN NEXTION ID: {_secilenFotoId}";
                        TxtImgPlaceholder.Foreground = new System.Windows.Media.SolidColorBrush(System.Windows.Media.Color.FromRgb(102, 252, 241));
                    }
                    else
                    {
                        // Kullanıcı dosya adını "vesikalik.jpg" yaptıysa kod ID bulamaz ve uyarır.
                        MessageBox.Show("Lütfen dosya adını Nextion Picture ID'si olarak ayarlayın (Örn: 0.jpg, 12.png).", "Geçersiz İsim", MessageBoxButton.OK, MessageBoxImage.Error);
                    }
                }
                catch (Exception ex)
                {
                    MessageBox.Show("Hata: " + ex.Message);
                }
            }
        }

        private void BtnFotoGonder_Click(object sender, RoutedEventArgs e)
        {
            // Kullanıcı resim seçmeden "Gönder" butonuna bastıysa işlemi iptal et.
            if (_secilenFotoId == 255)
            {
                MessageBox.Show("Lütfen önce geçerli ID'ye sahip bir fotoğraf seçin!", "Uyarı", MessageBoxButton.OK, MessageBoxImage.Warning);
                return;
            }

            // Sıkı Sınır Koruması: Nextion editördeki 7..20 aralığını denetle
            if (_secilenFotoId < 7 || _secilenFotoId > 20)
            {
                MessageBox.Show("Seçilen fotoğraf ID'si Nextion sınırları dışında! (Görseller 7 ile 20 arasında olmalıdır).",
                    "Geçersiz Nextion ID", MessageBoxButton.OK, MessageBoxImage.Error);
                return;
            }

            // Komut 0x02: Fotoğraf Tetikleme. Payload sadece seçilen Nextion ID'si (1 byte), tek paket.
            SendPacketToHardware(0x02, 0, new byte[] { _secilenFotoId }, true);
            Dispatcher.Invoke(() => TxtStatusLog.Text = $"[TX -> COM] Nextion Ekranında ID:{_secilenFotoId} numaralı fotoğrafı açma emri fırlatıldı.");
        }
    }
}