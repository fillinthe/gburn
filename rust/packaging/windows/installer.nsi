; GBurn setup (x64): per user, no administrator rights, into %LOCALAPPDATA%\Programs\GBurn, so the in-app updater
; can still replace the files. Start menu entry, desktop shortcut (tick box on the last page, on by default), .gburn
; opens in GBurn, an entry in Installed apps with an uninstaller. Over an older copy it just updates (settings kept).
; Uninstall removes the program only. Built by installer.sh (makensis -DVERSION -DSRC -DICON -DOUTFILE).
; Silent: setup.exe /S   (uninstall: uninstall.exe /S). Settings in %APPDATA% are never touched.
Unicode true
SetCompressor /SOLID lzma
!include MUI2.nsh
!include LogicLib.nsh

Name "GBurn"
OutFile "${OUTFILE}"
InstallDir "$LOCALAPPDATA\Programs\GBurn"
RequestExecutionLevel user
ManifestDPIAware true
VIProductVersion "${VERSION}.0"
VIAddVersionKey "ProductName" "GBurn"
VIAddVersionKey "FileDescription" "GBurn Setup"
VIAddVersionKey "FileVersion" "${VERSION}"
VIAddVersionKey "ProductVersion" "${VERSION}"
VIAddVersionKey "LegalCopyright" "GWorkshop"

!define MUI_ICON "${ICON}"
!define MUI_UNICON "${ICON}"
!define MUI_FINISHPAGE_RUN "$INSTDIR\gburn.exe"
; the "readme" tick box is NSIS's usual way to offer one more choice on the last page: here, the desktop shortcut
!define MUI_FINISHPAGE_SHOWREADME ""
!define MUI_FINISHPAGE_SHOWREADME_TEXT "Desktop shortcut"
!define MUI_FINISHPAGE_SHOWREADME_FUNCTION DesktopShortcut
!define MUI_FINISHPAGE_LINK "From GWorkshop · gworkshop.app"
!define MUI_FINISHPAGE_LINK_LOCATION "https://gworkshop.app"
!insertmacro MUI_PAGE_INSTFILES
!insertmacro MUI_PAGE_FINISH
!insertmacro MUI_UNPAGE_CONFIRM
!insertmacro MUI_UNPAGE_INSTFILES
!insertmacro MUI_LANGUAGE "English"
!insertmacro MUI_LANGUAGE "Spanish"
!insertmacro MUI_LANGUAGE "German"
!insertmacro MUI_LANGUAGE "French"
!insertmacro MUI_LANGUAGE "Italian"
!insertmacro MUI_LANGUAGE "PortugueseBR"
!insertmacro MUI_LANGUAGE "Dutch"
!insertmacro MUI_LANGUAGE "Polish"
!insertmacro MUI_LANGUAGE "Turkish"
!insertmacro MUI_LANGUAGE "Japanese"
!insertmacro MUI_LANGUAGE "SimpChinese"
!insertmacro MUI_LANGUAGE "Korean"
!insertmacro MUI_LANGUAGE "Vietnamese"

!define UNKEY "Software\Microsoft\Windows\CurrentVersion\Uninstall\GBurn"

Function DesktopShortcut
  CreateShortcut "$DESKTOP\GBurn.lnk" "$INSTDIR\gburn.exe"
FunctionEnd

Section
  SetOutPath "$INSTDIR"
  ; a running GBurn can't be overwritten but can step aside (the app clears *.old at its next start, like its updater)
  Rename "$INSTDIR\gburn.exe" "$INSTDIR\gburn.exe.old"
  Rename "$INSTDIR\gburn-link.exe" "$INSTDIR\gburn-link.exe.old"
  ClearErrors
  File /r "${SRC}\*.*"
  WriteUninstaller "$INSTDIR\uninstall.exe"
  CreateShortcut "$SMPROGRAMS\GBurn.lnk" "$INSTDIR\gburn.exe"
  ${If} ${Silent}  ; no last page to tick: the default (on)
    Call DesktopShortcut
  ${EndIf}
  WriteRegStr HKCU "${UNKEY}" "DisplayName" "GBurn"
  WriteRegStr HKCU "${UNKEY}" "DisplayVersion" "${VERSION}"
  WriteRegStr HKCU "${UNKEY}" "Publisher" "GWorkshop"
  WriteRegStr HKCU "${UNKEY}" "DisplayIcon" "$INSTDIR\gburn.exe"
  WriteRegStr HKCU "${UNKEY}" "InstallLocation" "$INSTDIR"
  WriteRegStr HKCU "${UNKEY}" "URLInfoAbout" "https://gburn.app"
  WriteRegStr HKCU "${UNKEY}" "UninstallString" '"$INSTDIR\uninstall.exe"'
  WriteRegStr HKCU "${UNKEY}" "QuietUninstallString" '"$INSTDIR\uninstall.exe" /S'
  WriteRegDWORD HKCU "${UNKEY}" "NoModify" 1
  WriteRegDWORD HKCU "${UNKEY}" "NoRepair" 1
  WriteRegStr HKCU "Software\Classes\.gburn" "" "GBurn.Design"
  WriteRegStr HKCU "Software\Classes\GBurn.Design" "" "GBurn design"
  WriteRegStr HKCU "Software\Classes\GBurn.Design\DefaultIcon" "" "$INSTDIR\gburn.exe,0"
  WriteRegStr HKCU "Software\Classes\GBurn.Design\shell\open\command" "" '"$INSTDIR\gburn.exe" "%1"'
  System::Call 'shell32::SHChangeNotify(i 0x08000000, i 0, p 0, p 0)'
SectionEnd

Section "Uninstall"
  Delete "$INSTDIR\gburn.exe"
  Delete "$INSTDIR\gburn-link.exe"
  Delete "$INSTDIR\README.txt"
  Delete "$INSTDIR\run-tests.cmd"
  Delete "$INSTDIR\*.old"  ; left by the in-app update (it unpacks the whole zip here)
  Delete "$INSTDIR\uninstall.exe"
  RMDir /r "$INSTDIR\software"
  RMDir "$INSTDIR"
  Delete "$SMPROGRAMS\GBurn.lnk"
  Delete "$DESKTOP\GBurn.lnk"
  DeleteRegKey HKCU "${UNKEY}"
  DeleteRegKey HKCU "Software\Classes\GBurn.Design"
  ReadRegStr $0 HKCU "Software\Classes\.gburn" ""
  ${If} $0 == "GBurn.Design"
    DeleteRegKey HKCU "Software\Classes\.gburn"
  ${EndIf}
  System::Call 'shell32::SHChangeNotify(i 0x08000000, i 0, p 0, p 0)'
SectionEnd
