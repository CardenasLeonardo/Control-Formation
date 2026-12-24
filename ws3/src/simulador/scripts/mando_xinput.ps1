<#
  mando_xinput.ps1 - Lee un mando Xbox en Windows (XInput, sin instalar nada)
  y envia sus ejes y botones por UDP a WSL para el puente ROS 2 (T-269).

  XInput esta en xinput1_4.dll, incluida en Windows 10/11. Se accede por
  P/Invoke desde PowerShell, de modo que no hace falta instalar drivers ni
  paquetes: basta con que el mando este emparejado por Bluetooth y Windows
  lo reconozca como mando (se ve en "Dispositivos Bluetooth").

  Uso:
    powershell -ExecutionPolicy Bypass -File mando_xinput.ps1 -DestIP <ip_wsl> [-Puerto 9001] [-Hz 50] [-IndiceMando 0]

  <ip_wsl> es la IP de eth0 de WSL (en WSL:  ip addr show eth0 | grep 'inet ').
  Detener con Ctrl+C.

  -IndiceMando (T-306): indice de mando XInput, 0-3 (XInputGetState soporta
  hasta 4 mandos simultaneos emparejados por Bluetooth/USB). Para pilotear
  la formacion Y el robot intruso a la vez con DOS mandos, abrir DOS
  terminales de PowerShell, una por mando, cada una con su -IndiceMando y
  su -Puerto (9001 para el mando 0 de la formacion, 9002 para el mando 1
  del intruso) — ver guia_mando_xbox.md, Fase 3.

  Formato enviado (una linea ASCII por paquete):
    JOY,lx,ly,rx,ry,lt,rt,dpad_x,dpad_y,b0,b1,...,bN
  Ejes en [-1,1] (gatillos en [0,1]); botones 0/1. El orden de ejes y botones
  replica el del driver 'joy' estandar de Linux para un mando Xbox.
#>
param(
    [Parameter(Mandatory = $true)] [string] $DestIP,
    [int] $Puerto = 9001,
    [int] $Hz = 50,
    [ValidateRange(0, 3)] [int] $IndiceMando = 0
)

$signature = @'
using System;
using System.Runtime.InteropServices;
public static class XInputNative {
    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_GAMEPAD {
        public ushort wButtons;
        public byte bLeftTrigger;
        public byte bRightTrigger;
        public short sThumbLX;
        public short sThumbLY;
        public short sThumbRX;
        public short sThumbRY;
    }
    [StructLayout(LayoutKind.Sequential)]
    public struct XINPUT_STATE {
        public uint dwPacketNumber;
        public XINPUT_GAMEPAD Gamepad;
    }
    [DllImport("xinput1_4.dll")]
    public static extern uint XInputGetState(uint dwUserIndex, ref XINPUT_STATE pState);
}
'@
Add-Type -TypeDefinition $signature

# Mapa de bits de XInput -> indices del driver 'joy' de Linux para Xbox.
# Orden de salida: A B X Y LB RB VIEW MENU XBOX L3 R3  (XBOX no lo da XInput,
# se envia 0). D-pad va como EJES 6 (horizontal) y 7 (vertical) en [-1,0,1],
# igual que el driver 'joy' estandar de Linux (T-281; antes no se enviaba).
$BIT = @{
    DPAD_UP=0x0001; DPAD_DOWN=0x0002; DPAD_LEFT=0x0004; DPAD_RIGHT=0x0008
    START=0x0010; BACK=0x0020; L3=0x0040; R3=0x0080
    LB=0x0100; RB=0x0200; A=0x1000; B=0x2000; X=0x4000; Y=0x8000
}

function Normalize-Thumb([Int16] $v) {
    # XInput entrega [-32768, 32767]; se normaliza a [-1,1].
    $f = [double] $v / 32767.0
    if ($f -lt -1.0) { $f = -1.0 }
    if ($f -gt 1.0) { $f = 1.0 }
    return $f
}

$udp = New-Object System.Net.Sockets.UdpClient
$udp.Connect($DestIP, $Puerto)
$state = New-Object XInputNative+XINPUT_STATE
$periodoMs = [int](1000 / $Hz)

Write-Host "Enviando mando #${IndiceMando} a ${DestIP}:${Puerto} a ${Hz} Hz. Ctrl+C para salir."

while ($true) {
    $res = [XInputNative]::XInputGetState([uint32] $IndiceMando, [ref] $state)
    if ($res -eq 0) {
        $g = $state.Gamepad
        $lx = Normalize-Thumb $g.sThumbLX
        # Nota: ly y ry se envian tal cual; el driver de Linux entrega el eje
        # vertical con arriba = +1, igual que XInput, asi que no se invierte aqui.
        $ly = Normalize-Thumb $g.sThumbLY
        $rx = Normalize-Thumb $g.sThumbRX
        $ry = Normalize-Thumb $g.sThumbRY
        $lt = [double] $g.bLeftTrigger / 255.0
        $rt = [double] $g.bRightTrigger / 255.0

        $b = $g.wButtons
        function On([int] $mask) { if (($b -band $mask) -ne 0) { 1 } else { 0 } }
        # D-pad como ejes: dpad_x (-1 izq, +1 der), dpad_y (-1 abajo, +1 arriba).
        $dpadX = 0
        if (($b -band $BIT.DPAD_RIGHT) -ne 0) { $dpadX = 1 }
        elseif (($b -band $BIT.DPAD_LEFT) -ne 0) { $dpadX = -1 }
        $dpadY = 0
        if (($b -band $BIT.DPAD_UP) -ne 0) { $dpadY = 1 }
        elseif (($b -band $BIT.DPAD_DOWN) -ne 0) { $dpadY = -1 }

        # Orden A B X Y LB RB VIEW(BACK) MENU(START) XBOX L3 R3
        $botones = @(
            (On $BIT.A), (On $BIT.B), (On $BIT.X), (On $BIT.Y),
            (On $BIT.LB), (On $BIT.RB), (On $BIT.BACK), (On $BIT.START),
            0, (On $BIT.L3), (On $BIT.R3)
        )

        $ci = [System.Globalization.CultureInfo]::InvariantCulture
        function Fmt([double] $v) { $v.ToString('0.000', $ci) }
        $campos = @(
            (Fmt $lx), (Fmt $ly), (Fmt $rx), (Fmt $ry), (Fmt $lt), (Fmt $rt),
            (Fmt $dpadX), (Fmt $dpadY)
        ) + $botones
        $linea = 'JOY,' + ($campos -join ',') + "`n"
        $bytes = [System.Text.Encoding]::ASCII.GetBytes($linea)
        [void] $udp.Send($bytes, $bytes.Length)
    }
    Start-Sleep -Milliseconds $periodoMs
}
