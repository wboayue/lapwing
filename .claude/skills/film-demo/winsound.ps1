# Windows' mute, and RealFlight's sound settings as last saved. ARG: 0 unmutes, 1 mutes, -1 only reads.
Add-Type -TypeDefinition @'
using System; using System.Runtime.InteropServices;
// The COM interfaces' methods in order, those not called as placeholders.
[Guid("5CDF2C82-841E-4546-9722-0CF74078229A"),InterfaceType(ComInterfaceType.InterfaceIsIUnknown)] public interface IAudioEndpointVolume { [PreserveSig] int a();[PreserveSig] int b();[PreserveSig] int c();[PreserveSig] int d();[PreserveSig] int e();[PreserveSig] int f();[PreserveSig] int g();[PreserveSig] int h();[PreserveSig] int i();[PreserveSig] int j();[PreserveSig] int k();[PreserveSig] int SetMute(int mute,IntPtr context);[PreserveSig] int GetMute(out int mute); }
[Guid("D666063F-1587-4E43-81F1-B948E807363F"),InterfaceType(ComInterfaceType.InterfaceIsIUnknown)] public interface IMMDevice { [PreserveSig] int Activate(ref Guid id,int context,IntPtr p,[MarshalAs(UnmanagedType.IUnknown)] out object o); }
[Guid("A95664D2-9614-4F35-A746-DE8DB63617E6"),InterfaceType(ComInterfaceType.InterfaceIsIUnknown)] public interface IMMDeviceEnumerator { [PreserveSig] int a();[PreserveSig] int GetDefaultAudioEndpoint(int flow,int role,out IMMDevice d); }
[ComImport,Guid("BCDE0395-E52F-467C-8E3D-C4579291692E")] public class MMDeviceEnumerator {}
public class Sound { public static int Mute(int want) {
  IMMDevice d; object o; int was, set=0; var id=typeof(IAudioEndpointVolume).GUID;
  Marshal.ThrowExceptionForHR(((IMMDeviceEnumerator)new MMDeviceEnumerator()).GetDefaultAudioEndpoint(0,1,out d));
  Marshal.ThrowExceptionForHR(d.Activate(ref id,23,IntPtr.Zero,out o)); var v=(IAudioEndpointVolume)o;
  Marshal.ThrowExceptionForHR(v.GetMute(out was)); if(want>=0) set=v.SetMute(want,IntPtr.Zero);
  Marshal.ThrowExceptionForHR(set); return was; } }
'@
$ini = Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'RealFlight Evolution\RealFlight64.ini'
function Setting($name) { $m = Select-String -Path $ini -Pattern "^$name=BOOL:(\w+)" | Select -First 1; if($m) { $m.Matches[0].Groups[1].Value } else { '' } }
try { $r = @{ was_muted = [Sound]::Mute(ARG); sound = (Setting 'SoundEnabled'); airport = (Setting 'AirportSoundsTurnedOn') } }
catch { $r = @{ error = "$_" } }
"RESULT " + ($r | ConvertTo-Json -Compress)
