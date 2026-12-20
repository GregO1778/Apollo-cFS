[Setup]
AppId=ApolloFlightLab
AppName=Apollo Flight Lab
AppVersion=0.1.0
DefaultDirName={localappdata}\Programs\ApolloFlightLab
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
OutputDir=..\dist
OutputBaseFilename=Apollo-Flight-Lab-win-x64
Compression=lzma2
[Files]
Source: "..\bin\apollo.dll"; DestDir: "{app}\bin"
Source: "..\core\*.h"; DestDir: "{app}\core"
Source: "..\core\apollo.c"; DestDir: "{app}\core"
Source: "..\web\*"; DestDir: "{app}\web"
Source: "..\*.py"; DestDir: "{app}"
Source: "launch.cmd"; DestDir: "{app}"
[Icons]
Name: "{userprograms}\Apollo Flight Lab"; Filename: "{app}\launch.cmd"
