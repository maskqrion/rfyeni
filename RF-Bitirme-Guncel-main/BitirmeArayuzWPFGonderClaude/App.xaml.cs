using System;
using System.Configuration;
using System.Data;
using System.Windows;

namespace BitirmeArayuzWPFGonder
{
    /// <summary>
    /// Interaction logic for App.xaml
    /// </summary>
    public partial class App : Application
    {
        public App()
        {
            // K1 son-çare güvenlik ağı: UI thread'inde yakalanmamış bir istisna uygulamayı çökertmesin.
            DispatcherUnhandledException += (s, e) =>
            {
                MessageBox.Show(
                    "Beklenmeyen bir hata yakalandı, uygulama çalışmaya devam ediyor:\n" + e.Exception.Message,
                    "Hata", MessageBoxButton.OK, MessageBoxImage.Warning);
                e.Handled = true; // Çökmeyi engelle
            };

            // Arka plan thread'lerinde (ör. SerialPort iç event thread'i) son-çare gözlem noktası.
            // NOT: .NET'te gerçekten unhandled bir background istisnası süreci yine de sonlandırabilir;
            // K1'in asıl koruması MainWindow'daki ErrorReceived + snapshot/try-catch desenidir.
            AppDomain.CurrentDomain.UnhandledException += (s, e) =>
            {
                /* observe-only */
            };
        }
    }

}
