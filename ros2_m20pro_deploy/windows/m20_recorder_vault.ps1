[CmdletBinding()]
param(
    [Parameter(Mandatory)][ValidateSet('read','write','forget')][string]$Action,
    [ValidatePattern('^[a-f0-9]{32}$')][string]$TestId,
    [switch]$Nos
)
# The production target is fixed. Tests can only operate in their own namespace.
$ErrorActionPreference='Stop'
$target='M20/Recorder/user@10.21.31.104'
if ($Nos) { $target='M20/Planner/user@10.21.31.106' }
if ($TestId) { $target="M20/RecorderTest/$TestId" }
[Console]::InputEncoding = [Text.UTF8Encoding]::new($false)
[Console]::OutputEncoding = [Text.UTF8Encoding]::new($false)
Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;
using System.ComponentModel;

public static class M20Vault {
    const int Generic = 1, LocalMachine = 2, NotFound = 1168;
    [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
    struct Credential {
        public int Flags, Type;
        public string TargetName, Comment;
        public System.Runtime.InteropServices.ComTypes.FILETIME LastWritten;
        public int BlobSize;
        public IntPtr Blob;
        public int Persist, AttributeCount;
        public IntPtr Attributes;
        public string TargetAlias, UserName;
    }
    [DllImport("advapi32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    static extern bool CredReadW(string name,int type,int flags,out IntPtr data);
    [DllImport("advapi32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    static extern bool CredWriteW(ref Credential data,int flags);
    [DllImport("advapi32.dll", CharSet=CharSet.Unicode, SetLastError=true)]
    static extern bool CredDeleteW(string name,int type,int flags);
    [DllImport("advapi32.dll")]
    static extern void CredFree(IntPtr data);

    public static string Read(string name) {
        IntPtr p;
        if (!CredReadW(name,Generic,0,out p)) {
            int code=Marshal.GetLastWin32Error();
            if (code==NotFound) return "";
            throw new Win32Exception(code);
        }
        try {
            var c=(Credential)Marshal.PtrToStructure(p,typeof(Credential));
            return Marshal.PtrToStringUni(c.Blob,c.BlobSize/2);
        } finally { CredFree(p); }
    }
    public static void Write(string name,string text) {
        if (String.IsNullOrEmpty(text) || text.Length>1280 || text.IndexOf('\0')>=0)
            throw new ArgumentException("Invalid credential size or format");
        var c=new Credential { Type=Generic, TargetName=name, UserName="user",
            Persist=LocalMachine, BlobSize=text.Length*2, Blob=Marshal.StringToCoTaskMemUni(text) };
        try {
            if (!CredWriteW(ref c,0)) throw new Win32Exception(Marshal.GetLastWin32Error());
        } finally { Marshal.ZeroFreeCoTaskMemUnicode(c.Blob); }
    }
    public static void Forget(string name) {
        if (!CredDeleteW(name,Generic,0)) {
            int code=Marshal.GetLastWin32Error();
            if (code!=NotFound) throw new Win32Exception(code);
        }
    }
}
'@
switch ($Action) {
    'read' {
        if (![Console]::IsOutputRedirected) { throw 'Private pipe required.' }
        [Console]::Write([M20Vault]::Read($target))
    }
    'write' {
        if (![Console]::IsInputRedirected) { throw 'Private pipe required.' }
        [M20Vault]::Write($target,[Console]::In.ReadToEnd())
    }
    'forget' { [M20Vault]::Forget($target) }
}
