using System;
using System.IO;
using System.Text;
using System.Diagnostics;
using System.Drawing;
using System.Windows.Forms;
using System.Runtime.InteropServices;
using System.Threading.Tasks;
using Microsoft.Web.WebView2.Core;
using Microsoft.Web.WebView2.WinForms;

internal sealed class StudioWindow : Form
{
    private readonly WebView2 panel;
    private readonly Uri studio;
    private readonly string profile, probe;
    private readonly Label loading;
    private bool testing { get { return !String.IsNullOrEmpty(probe); } }
    private bool capturing;
    private bool captured;

    [DllImport("user32.dll")]
    private static extern bool SetProcessDpiAwarenessContext(IntPtr mode);
    [DllImport("dwmapi.dll")]
    private static extern int DwmSetWindowAttribute(IntPtr h, int attribute, ref int value, int bytes);

    private void CaptionColors(bool night)
    {
        if(IsDisposed || !IsHandleCreated)return;
        try{
            int dark=night?1:0, color=night?0x1f150e:0xfffdfb;
            DwmSetWindowAttribute(Handle,20,ref dark,4);
            DwmSetWindowAttribute(Handle,35,ref color,4);
        }
        catch(EntryPointNotFoundException){}
        catch(DllNotFoundException){}
    }

    private StudioWindow(Uri address,string storage, string report)
    {
        studio=address;
        profile=storage;
        probe=report;
        Text="Dummy Studio X";
        Icon=Icon.ExtractAssociatedIcon(Application.ExecutablePath);
        StartPosition=FormStartPosition.CenterScreen;
        var working=Screen.PrimaryScreen.WorkingArea;
        Size=new Size(Math.Min(1520,(int)(working.Width*.92)),Math.Min(988,(int)(working.Height*.92)));
        MinimumSize=new Size(Math.Min(960,working.Width),Math.Min(675,working.Height));
        BackColor=Color.FromArgb(14,21,31);
        if(working.Width<=1480 && !testing)WindowState=FormWindowState.Maximized;
        if(testing){ ShowInTaskbar=false; Opacity=0; }
        loading=new Label{Text="Dummy Studio X",Dock=DockStyle.Fill,TextAlign=ContentAlignment.MiddleCenter,
                          ForeColor=Color.FromArgb(217,232,249),Font=new Font("Times New Roman",15f,FontStyle.Bold)};
        panel=new WebView2{Dock=DockStyle.Fill,DefaultBackgroundColor=BackColor};
        Controls.Add(panel);
        Controls.Add(loading);
        loading.BringToFront();
        Shown+=(s,e)=>{CaptionColors(true);TraceTest("shown");Initialize();};
    }
    private void TraceTest(string value){
        if(testing)File.AppendAllText(probe+".log",DateTime.Now.ToString("HH:mm:ss.fff")+" "+value+"\n");
    }
    private bool internalPage(string url)
    {
        Uri target;
        return Uri.TryCreate(url,UriKind.Absolute,out target) && target.Scheme==studio.Scheme && target.Authority==studio.Authority;
    }
    private async void Initialize()
    {
        try
        {
            var env=await CoreWebView2Environment.CreateAsync(null,profile);
            TraceTest("environment");
            if(IsDisposed)return;
            await panel.EnsureCoreWebView2Async(env);
            TraceTest("core");
            var view=panel.CoreWebView2;
            view.DocumentTitleChanged+=(s,e)=>{CaptionColors(!view.DocumentTitle.EndsWith(" · 亮色"));};
            view.Settings.AreDevToolsEnabled=false;
            view.Settings.IsStatusBarEnabled=false;
            view.Settings.AreDefaultContextMenusEnabled=false;
            view.Settings.IsZoomControlEnabled=true;
            view.Settings.AreHostObjectsAllowed=false;
            view.Settings.IsWebMessageEnabled=false;
            view.PermissionRequested+=(s,e)=>{
                e.State=e.PermissionKind==CoreWebView2PermissionKind.ClipboardRead && internalPage(e.Uri) ?
                       CoreWebView2PermissionState.Default : CoreWebView2PermissionState.Deny;
            };
            view.NavigationStarting+=(s,e)=>{if(!internalPage(e.Uri) && !e.Uri.StartsWith("blob:"+studio.AbsoluteUri))e.Cancel=true;};
            view.NewWindowRequested+=(s,e)=>{
                e.Handled=true;
                if(internalPage(e.Uri) && (new Uri(e.Uri)).AbsolutePath=="/licenses.txt")
                    Process.Start(new ProcessStartInfo(e.Uri){UseShellExecute=true});
            };
            view.DownloadStarting+=(s,e)=>{
                if(!e.DownloadOperation.Uri.StartsWith("blob:"+studio.AbsoluteUri)){ e.Cancel=true;return; }
                using(var dialog=new SaveFileDialog()){
                    dialog.FileName=Path.GetFileName(e.ResultFilePath);
                    dialog.Title="保存 Dummy Studio X 文件";
                    dialog.OverwritePrompt=true;
                    if(dialog.ShowDialog(this)==DialogResult.OK){
                        e.ResultFilePath=dialog.FileName;
                        e.Handled=true;
                    }else e.Cancel=true;
                }
            };
            view.NavigationCompleted+=(s,e)=>{
                if(!e.IsSuccess){Fail("WebView2 navigation "+e.WebErrorStatus);return;}
                loading.Visible=false;
                TraceTest("loaded");
                if(testing)CaptureReport();
            };
            view.Navigate(studio.AbsoluteUri);
        }
        catch(Exception e){ Fail(e.ToString()); }
    }

    private async void CaptureReport()
    {
        if(capturing)return;
        capturing=true;
        try{
            var view=panel.CoreWebView2;
            for(int i=0;i<75;i++){
                await Task.Delay(700);
                string ready=await view.ExecuteScriptAsync("document.body.dataset.ready==='yes' && document.querySelectorAll('canvas').length===1 && document.querySelector('.knot')!==null");
                if(ready=="true"){
                    await Task.Delay(1050);
                    string result=await view.ExecuteScriptAsync("({title:document.title,ready:document.body.dataset.ready,canvas:document.querySelectorAll('canvas').length,width:innerWidth,height:innerHeight,text:document.body.innerText.slice(0,700)})");
                    File.WriteAllText(probe,result,new UTF8Encoding(false));
                    using(var fs=File.Create(Path.ChangeExtension(probe,".png")))
                        await view.CapturePreviewAsync(CoreWebView2CapturePreviewImageFormat.Png,fs);
                    if(probe.EndsWith("-bench.json",StringComparison.OrdinalIgnoreCase))
                        await CaptureBenchReport(view);
                    captured=true;
                    Close();
                    return;
                }
            }
            Fail("Window timed out. "+await view.ExecuteScriptAsync("document.body.innerText.slice(0,500)"));
        }catch(Exception e){Fail(e.ToString());}
    }

    private async Task WaitForBench(CoreWebView2 view, string predicate)
    {
        for(int i=0;i<85;i++){
            if(await view.ExecuteScriptAsync("!!("+predicate+")")=="true")return;
            await Task.Delay(180);
        }
        throw new Exception("Virtual bench probe timed out. "+await view.ExecuteScriptAsync("document.body.innerText.slice(0,600)"));
    }

    // Only reached with an explicit --desktop-smoke ...-bench.json in an isolated WebView profile.
    private async Task CaptureBenchReport(CoreWebView2 view)
    {
        TraceTest("trial");
        await view.ExecuteScriptAsync("Array.from(document.querySelectorAll('nav button')).find(e=>e.textContent.trim()==='试验台').click()");
        await WaitForBench(view,"document.querySelector('.bench-closeup') && !document.querySelector('.bench-loading')");
        await view.ExecuteScriptAsync("document.querySelector('.bench-closeup').click()");
        await WaitForBench(view,"document.querySelector('.gate-summary.verified') && document.querySelectorAll('.gate-sheet .valid').length===10");
        TraceTest("diagnostics ok");
        await view.ExecuteScriptAsync("document.querySelector('.gate-actions button:last-child').click()");
        await WaitForBench(view,"!document.querySelector('.gate-sheet')");
        await view.ExecuteScriptAsync("document.querySelector('.bench-tabs button:last-child').click()");
        await WaitForBench(view,"document.querySelector('.bench-verdict.pass') && document.querySelector('.bench-force')");
        await view.ExecuteScriptAsync("Array.from(document.querySelectorAll('.bench-steps button')).find(e=>e.textContent==='平移').click()");
        await Task.Delay(600);
        await view.ExecuteScriptAsync("document.querySelector('.bench-closeup').click()");
        await Task.Delay(800);
        await WaitForBench(view,"document.querySelector('.bench-closeup[aria-pressed=true]')");
        using(var fs=File.Create(Path.ChangeExtension(probe,".trial.png")))
            await view.CapturePreviewAsync(CoreWebView2CapturePreviewImageFormat.Png,fs);
        string result=await view.ExecuteScriptAsync("({checks:10,source:document.querySelector('.bench-verdict').innerText,contact:document.querySelector('.bench-force').innerText,engine:document.querySelector('.bench-tag').innerText,recompute:!!document.querySelector('.bench-sliders'),width:innerWidth,height:innerHeight})");
        File.WriteAllText(Path.ChangeExtension(probe,".trial.json"),result,new UTF8Encoding(false));
        TraceTest("grasp ok");
    }

    private void Fail(string message)
    {
        Console.Error.WriteLine(message);
        if(testing)File.WriteAllText(probe+".error",message);
        Environment.ExitCode=3;
        Close();
    }

    protected override void OnFormClosed(FormClosedEventArgs e)
    {
        TraceTest("closed "+e.CloseReason);
        if(testing && !captured && Environment.ExitCode==0)Environment.ExitCode=7;
        panel.Dispose();
        base.OnFormClosed(e);
    }

    [STAThread]
    public static int Main(string[] args)
    {
        try{
            try{SetProcessDpiAwarenessContext(new IntPtr(-4));}catch(EntryPointNotFoundException){}
            if(args.Length!=3)return 4;
            var address=new Uri(args[0]);
            if(address.Host!="127.0.0.1" || address.Scheme!="http")return 4;
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new StudioWindow(address,args[1],args[2]));
            return Environment.ExitCode;
        }
        catch(Exception e){Console.Error.WriteLine(e.ToString());return 5;}
    }
}
