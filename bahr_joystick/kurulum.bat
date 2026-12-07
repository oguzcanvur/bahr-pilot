@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
title BAHR-GCS kurulum

echo ================================================
echo   BAHR-GCS yer kontrol arayüzü - kurulum
echo ================================================
echo.

rem --- Python bul (3.10 veya üstü) ---
set "PY="
where py >nul 2>nul && py -3 -c "import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)" >nul 2>nul && set "PY=py -3"
if not defined PY (
    where python >nul 2>nul && python -c "import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)" >nul 2>nul && set "PY=python"
)
if not defined PY (
    echo [HATA] Python 3.10 veya üstü bulunamadı.
    echo        https://www.python.org/downloads/ adresinden indirip kur.
    echo        Kurarken "Add python.exe to PATH" kutusunu işaretle, sonra bu dosyayı tekrar çalıştır.
    echo.
    pause
    exit /b 1
)
for /f "delims=" %%v in ('%PY% -c "import sys; print(sys.version.split()[0])"') do set "PYVER=%%v"
echo Python %PYVER% bulundu.

%PY% -c "import tkinter" >nul 2>nul
if errorlevel 1 (
    echo [HATA] Bu Python kurulumunda tkinter yok. python.org kurulumunda "tcl/tk and IDLE" seçeneğini işaretle.
    pause
    exit /b 1
)

rem --- sanal ortam (.venv) ---
if not exist ".venv\Scripts\python.exe" (
    echo Sanal ortam oluşturuluyor: .venv
    %PY% -m venv .venv
    if errorlevel 1 (
        echo [HATA] Sanal ortam oluşturulamadı.
        pause
        exit /b 1
    )
) else (
    echo Sanal ortam zaten var: .venv
)

echo.
echo Paketler kuruluyor (ilk seferde birkaç dakika sürebilir)...
".venv\Scripts\python.exe" -m pip install --upgrade pip --disable-pip-version-check -q
".venv\Scripts\python.exe" -m pip install -r pc\requirements.txt --disable-pip-version-check
if errorlevel 1 (
    echo.
    echo [HATA] Paketler kurulamadı. İnternet bağlantısını kontrol edip tekrar dene.
    pause
    exit /b 1
)

echo.
echo Kontrol ediliyor...
".venv\Scripts\python.exe" -c "import customtkinter, PIL, webview, win32gui, tkintermapview, requests, av; print('Tüm paketler yüklendi.')"
if errorlevel 1 (
    echo [HATA] Bazı paketler yüklenemedi; yukarıdaki hatayı kontrol et.
    pause
    exit /b 1
)

rem --- WebView2 (Leaflet haritası için; Windows 11'de hazır gelir) ---
set "WV2="
reg query "HKLM\SOFTWARE\WOW6432Node\Microsoft\EdgeUpdate\Clients\{F3017226-FE2A-4295-8BDF-00C3A9A7E4C5}" /v pv >nul 2>nul && set "WV2=1"
reg query "HKCU\Software\Microsoft\EdgeUpdate\Clients\{F3017226-FE2A-4295-8BDF-00C3A9A7E4C5}" /v pv >nul 2>nul && set "WV2=1"
if not defined WV2 (
    echo.
    echo [UYARI] Microsoft Edge WebView2 Runtime bulunamadı; Leaflet haritası açılmayabilir.
    echo         https://developer.microsoft.com/microsoft-edge/webview2/ adresinden kurabilirsin
    echo         ya da arayüzü "run.bat --map tk" ile yedek haritayla açabilirsin.
)

echo.
echo ================================================
echo   Kurulum tamam. Çalıştırmak için: run.bat
echo ================================================
echo.
pause
