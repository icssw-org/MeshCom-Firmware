// MCDLG-JS-BEGIN
// The page's own dialogs instead of the browser's alert()/confirm(). Colours come from the theme tokens
// (--mcbg, --mcgray, --mcbord, --mcred), so light/dark follows the page; sizes are rem/inherit, so the font size S/M/L follows.
// warn=1: severe warning, the text is red and the action button red-bordered; otherwise the normal text colour.
// mcDlg(title,text,btns,warn): btns = [[label,class,fn],...]; the first button is focused and is what Escape and the backdrop do.
// mcAlert(title,text,then,warn): one OK button. mcConfirm(title,text,okLabel,onYes,warn,onNo): Cancel (focused) and okLabel.
var mcDlgN=0;
function mcDlg(title,text,btns,warn){var n=++mcDlgN,w=document.createElement('div'),d=document.createElement('div'),h=document.createElement('h2'),p=document.createElement('p'),r=document.createElement('div'),bs=[],i,close,back=document.activeElement;
close=function(f){w.remove();if(back&&back.focus&&document.body.contains(back))back.focus();if(f)f();};
w.className='symback';d.className='symdlg mcdlg'+(warn?' dlgwarn':'');d.setAttribute('role',warn?'alertdialog':'dialog');d.setAttribute('aria-modal','true');d.setAttribute('tabindex','-1');d.setAttribute('aria-labelledby','mcdlgttl'+n);d.setAttribute('aria-describedby','mcdlgtxt'+n);
h.setAttribute('id','mcdlgttl'+n);h.textContent=title;d.appendChild(h);p.setAttribute('id','mcdlgtxt'+n);p.className='dlgtxt';p.textContent=text;d.appendChild(p);r.className='dlgbtns';
for(i=0;i<btns.length;i++)(function(b){var e=document.createElement('button');e.setAttribute('type','button');if(b[1])e.className=b[1];e.textContent=b[0];e.addEventListener('click',function(){close(b[2]);});r.appendChild(e);bs.push(e);})(btns[i]);
d.appendChild(r);
d.addEventListener('keydown',function(e){var j;if(e.key=='Escape'){e.preventDefault();close(btns[0][2]);}else if(e.key=='Tab'){e.preventDefault();j=bs.indexOf(document.activeElement);bs[(j+(e.shiftKey?bs.length-1:1))%bs.length].focus();}});
w.addEventListener('click',function(e){if(e.target==w)close(btns[0][2]);});
w.appendChild(d);document.body.appendChild(w);bs[0].focus();}
function mcAlert(title,text,then,warn){mcDlg(title,text,[['OK','',then]],warn);}
function mcConfirm(title,text,okLabel,onYes,warn,onNo){mcDlg(title,text,[['Cancel','',onNo],[okLabel,warn?'dlgdanger':'dlgok',onYes]],warn);}
// MCDLG-JS-END
// RM GUI: every request of the page carries `X-MC: 1`. Since WEB-GUARD-OFF-01 (2026-12-02) the node no
// longer checks it (no Host, Origin or X-MC rule); the header stays harmless and costs nothing.
(function(){var f=window.fetch;if(f){window.fetch=function(u,o){o=o||{};var h=new Headers(o.headers||{});h.set('X-MC','1');o.headers=h;return f.call(window,u,o);};}var s=window.XMLHttpRequest&&XMLHttpRequest.prototype.send;if(s){XMLHttpRequest.prototype.send=function(b){try{this.setRequestHeader('X-MC','1');}catch(e){}return s.call(this,b);};}})();
// these variables will hold the last loaded page name and sender in order to force a refresh
cpage="info";csender=undefined;
setInterval(autorefresh,30000);
// This function will be called in intervalls - can be used to auto-refresh content depending on what page is loaded
// WEB-UI-02: the WX and Position pages carry settings cards; a reload would wipe what the user is typing.
// mcEditing(): a field of the page has the focus, or a text / number / password field holds a value that differs from the rendered one,
// or the Telemetry / APRS-IS weather configurator holds an unsaved change (telDirty / awxDirty, reset by telInit() / awxInit() and after the save).
function mcEditing(){var c=document.getElementById('content_inner');if(!c)return false;var a=document.activeElement;if(a&&c.contains(a)&&/^(INPUT|SELECT|TEXTAREA)$/.test(a.tagName))return true;if((typeof telDirty!='undefined'&&telDirty&&c.querySelector('#telcard'))||(typeof posDirty!='undefined'&&posDirty&&c.querySelector('#poscard'))||(typeof awxDirty!='undefined'&&awxDirty&&c.querySelector('#awxcard')))return true;var f=c.querySelectorAll('.cardlayout input[type=text],.cardlayout input:not([type]),.cardlayout input[type=number],.cardlayout input[type=password]');for(var i=0;i<f.length;i++){if(f[i].value!==f[i].defaultValue)return true;}return false;}
function autorefresh() {if(cpage=='messages')updateMessages();if(cpage=='wx'&&!mcEditing())loadPage('wx',csender,false);if(cpage=='position'&&!mcEditing())loadPage('position',csender,false);if(cpage=='mheard')loadPage('mheard',csender,false);if(cpage=='path')loadPage('path',csender,false);if(cpage=='rxlog')loadPage('rxlog',csender,false);};
// this function is used to send a message from the browser via node to the mesh
//
// BP-09: the input fields used to be cleared unconditionally, right after
// xhttp.send() and without ever looking at the answer -- so a message the
// node refused (QRT) or dropped (QTA) took the operator's typed text with
// it, exactly the loss BP-09 fixes on the T-Deck and T-Deck Pro. The clear
// now waits for the response and only fires on "sendmessage ok"; every
// other outcome (refused / dropped / invalid / failed) leaves the text in
// place so it can be resent after the QRV. updateCharsLeft() is called
// from the handler because the onclick chain has long since run its own
// call by the time the answer arrives.
//
// IDEE-08: "sendmessage expired" means the firmware is expired and nothing was
// queued; the page shows a dialog (mcAlert, appended to body, so the
// updateMessages() of the Send onclick does not touch it) and keeps the text.
// Answers: ok, refused, dropped, invalid, failed, expired. Keep them in sync
// with send_message() in web_functions.cpp and tools/tests/test_webgui_sendexpired.mjs.
//
// The destination survives the send when it is a group number: the tab
// bar puts the selected group into #sendcall, and clearing it after every
// send silently turned the next quick message into a broadcast to '*'
// (DJ8MEH, 2026-09-11). A DM call sign is still cleared as before.
function sendMessage() {var xhttp=new XMLHttpRequest();xhttp.onreadystatechange=function(){if(this.readyState==4 && this.status==200 && this.responseText.indexOf("sendmessage ok")>=0){var sc=document.getElementById("sendcall");if(!/^[0-9]+$/.test(sc.value))sc.value=""; document.getElementById("messagetext").value=""; updateCharsLeft();}else if(this.readyState==4 && this.status==200 && this.responseText.indexOf("sendmessage expired")>=0){mcAlert("Not sent","Not sent: this firmware has expired. Please update the firmware.",null,1);}};xhttp.open("GET","/?sendmessage&tocall="+encodeURIComponent(document.getElementById("sendcall").value)+"&message="+encodeURIComponent(document.getElementById("messagetext").value),true);xhttp.send();}
// counts what is left of the node's 150-byte message limit (send_message() adds ":" or ":{call}").
// #1173: count UTF-8 bytes, not characters -- "ą" costs 2, an emoji 4 -- and cut an over-long
// text between characters (for..of walks code points, so no surrogate pair is split).
var mcEnc=new TextEncoder();function updateCharsLeft() {let maxlength=149;let call=document.getElementById("sendcall").value;if(call.length>0) {maxlength-=mcEnc.encode(call).length+2;}let t=document.getElementById("messagetext");let msglength=mcEnc.encode(t.value).length;if(msglength>maxlength){let out="";msglength=0;for(const ch of t.value){let b=mcEnc.encode(ch).length;if(msglength+b>maxlength)break;out+=ch;msglength+=b;}t.value=out;}document.getElementById("indicator_charsleft").innerHTML=maxlength-msglength;}
// MC-msg-history: BLEtoPhoneBuff/MAX_RING is only 20 slots and is shared
// with positions and acks, so a handful of new messages can push an old
// message out of the node's own ring within minutes. The browser tab
// keeps every message it has seen for the life of the page in
// mcHistory/mcSeen (capped at MC_HIST_MAX, oldest dropped first) so
// switching Info -> Messages -> Info -> Messages does not lose messages
// that scrolled out of the node's ring. This is browser memory only --
// node RAM is unchanged, and persisting the history to localStorage is
// deferred (not implemented in this round).
var mcSeen={};
var mcHistory=[];
var MC_HIST_MAX=200;
// MC-msg-tabs: this and the rest of the mcTab* functions live in the
// scaffold rather than sub_page_messages() because sub-pages are
// injected via innerHTML and their own <script> tags never run.
var mcTabSel='all';
try{var mcTabStored=localStorage.getItem('mcTab');if(mcTabStored!=null)mcTabSel=mcTabStored;}catch(e){}
// MC-msg-badges: unread-state model. mcReadIds is a session-only set of
// message ids the operator has definitely seen -- it survives while
// mcHistory holds the entry, but not a browser restart. mcWm holds, per
// tab key, a unix-time watermark below which everything on that tab
// counts as read; it is the only read-state that is persisted
// (localStorage 'mcWm'), because persisting the exact id set across days
// of ring turnover would grow without bound. A message is unread for a
// tab key when it is inbound (an own message-send is never unread), it
// matches that key's dst filter, its id has not been marked read this
// session, and its ts is strictly greater than that key's watermark --
// equal timestamps fall back to the id set, since an unsynced node clock
// can hand two independent messages the same second. Viewing "All"
// raises every tab's watermark to the newest message seen, because
// looking at the merged stream is defined as having read everything in
// it, not only the "all" tab itself.
var mcReadIds={};
var mcWm={};
try{var mcWmStored=localStorage.getItem('mcWm');if(mcWmStored!=null)mcWm=JSON.parse(mcWmStored);}catch(e){}if(typeof mcWm!=='object' || mcWm===null)mcWm={};
function mcSaveWm(){try{localStorage.setItem('mcWm',JSON.stringify(mcWm));}catch(e){}}
function mcTabMatchKey(key,dst){if(key=='all')return true;if(key=='*')return dst=='*';if(key=='dm')return dst!='*' && !/^[0-9]+$/.test(dst);return dst==key;}
function mcTabMatch(dst){return mcTabMatchKey(mcTabSel,dst);}
function mcUnreadCount(key){var wm=mcWm[key]||0;var n=0;for(var i=0;i<mcHistory.length;i++){var m=mcHistory[i];if(m.rx && mcTabMatchKey(key,m.dst) && !mcReadIds[m.id] && m.ts>wm)n++;}return n;}
// seeds the watermark of any tab key that has never had one (first visit
// to this browser, or a group number just added in setup) to the newest
// ts already known, so first load never shows a wall of unread badges
function mcSeedWm(){var btns=document.querySelectorAll('#mctabs .mctab');if(btns.length==0)return;var maxTs=0;for(var i=0;i<mcHistory.length;i++){if(mcHistory[i].ts>maxTs)maxTs=mcHistory[i].ts;}var changed=false;for(var j=0;j<btns.length;j++){var key=btns[j].getAttribute('data-tab');if(!(key in mcWm)){mcWm[key]=maxTs;changed=true;}}if(changed)mcSaveWm();}
// marks every history entry on the currently selected tab as read; viewing
// 'all' counts as having read every tab, so its watermark propagates to
// every configured tab key, not only 'all' itself
function mcMarkRead(){if(document.visibilityState==='hidden')return;var maxTs=0;var changed=false;for(var i=0;i<mcHistory.length;i++){var m=mcHistory[i];if(mcTabMatchKey(mcTabSel,m.dst)){if(!mcReadIds[m.id]){mcReadIds[m.id]=true;changed=true;}if(m.ts>maxTs)maxTs=m.ts;}}if(maxTs>(mcWm[mcTabSel]||0)){mcWm[mcTabSel]=maxTs;changed=true;}if(mcTabSel=='all'){var btns=document.querySelectorAll('#mctabs .mctab');for(var j=0;j<btns.length;j++){var key=btns[j].getAttribute('data-tab');if(maxTs>(mcWm[key]||0)){mcWm[key]=maxTs;changed=true;}}}if(changed)mcSaveWm();}
// the tab bar is re-rendered by the server on every loadPage('messages'),
// so badges are painted here on every call, never once at page load
function mcApplyTab(){var panel=document.getElementById('messages_panel');if(!panel)return;var els=panel.querySelectorAll('.message[data-dst]');for(var i=0;i<els.length;i++){els[i].hidden=!mcTabMatch(els[i].getAttribute('data-dst'));}mcSeedWm();mcMarkRead();var btns=document.querySelectorAll('#mctabs .mctab');for(var j=0;j<btns.length;j++){var key=btns[j].getAttribute('data-tab');btns[j].classList.toggle('mctab-on',key==mcTabSel);var label=key=='all'?'All':(key=='dm'?'DM':key);var cnt=mcUnreadCount(key);btns[j].innerHTML=label+(cnt>0?' <span class="mcbadge">'+cnt+'</span>':'');btns[j].classList.toggle('mctab-new',cnt>0);}}
function mcTab(btn){mcTabSel=btn.getAttribute('data-tab');try{localStorage.setItem('mcTab',mcTabSel);}catch(e){}var sc=document.getElementById('sendcall');if(sc){if(/^[0-9]+$/.test(mcTabSel))sc.value=mcTabSel;else if(mcTabSel=='*')sc.value='';}if(typeof updateCharsLeft==='function' && sc)updateCharsLeft();mcApplyTab();}
// messages that arrive while the tab is hidden must not count as read
// until the operator actually comes back to look at them
document.addEventListener('visibilitychange',function(){if(cpage=='messages')mcApplyTab();});
function mcHistIndex(id){for(var i=0;i<mcHistory.length;i++){if(mcHistory[i].id==id)return i;}return -1;}
// a tick is rank-monotone: the server's status ring is shared and churned and drops the tick of an old message, so a ranked-higher tick of the remembered entry survives (rank = index 0,1,4,3,2: heard < held < failed < ACK)
function mcTickKeep(h,el){if(!el.classList.contains('message-send'))return;var t=document.createElement('template');t.innerHTML=h;var o=t.content.querySelector('.mctick');if(!o)return;var n=el.querySelector('.mctick');var R=[0,1,4,3,2];if(n&&R[n.getAttribute('data-st')]>=R[o.getAttribute('data-st')])return;if(n)n.replaceWith(o);else{var p=el.querySelector('p');if(p)p.insertBefore(o,p.firstChild);}}
function mcMergeEntry(el){var id=el.getAttribute('data-id');var idx=mcHistIndex(id);if(idx>=0)mcTickKeep(mcHistory[idx].html,el);var html=el.outerHTML;var dst=el.getAttribute('data-dst')||'';var ts=parseInt(el.getAttribute('data-ts'))||0;var rx=el.classList.contains('message-received');if(idx<0){mcHistory.push({id:id,html:html,dst:dst,ts:ts,rx:rx});mcSeen[id]=true;if(mcHistory.length>MC_HIST_MAX){var dropped=mcHistory.shift();delete mcSeen[dropped.id];}}else{mcHistory[idx].html=html;mcHistory[idx].dst=dst;mcHistory[idx].ts=ts;mcHistory[idx].rx=rx;}}
function mcRemovePlaceholder(panel){var kids=panel.children;for(var i=kids.length-1;i>=0;i--){if(kids[i].tagName=='P')panel.removeChild(kids[i]);}}
// this function is an ayncronous loader that is used to update the received messages without re-loading the whole page, it will re-call itself after a timeout as long as the message-page is displayed
// it merges the response into mcHistory/mcSeen instead of overwriting the panel outright, so a message already on screen keeps its DOM position when only its ack mark changed
function mcProcessMessages(text,panel){var tmpl=document.createElement('template');tmpl.innerHTML=text;var els=tmpl.content.querySelectorAll('.message[data-id]');for(var i=0;i<els.length;i++){var el=els[i];var id=el.getAttribute('data-id');var existed=mcSeen.hasOwnProperty(id);mcMergeEntry(el);if(existed){var old=panel.querySelector('.message[data-id="'+id+'"]');if(old)old.replaceWith(el);}else{panel.appendChild(el);}}mcRemovePlaceholder(panel);if(mcHistory.length==0)panel.innerHTML='<p>No messages available.</p>';if(typeof mcApplyTab==='function')mcApplyTab();}
function updateMessages() {var xhttp=new XMLHttpRequest();xhttp.onreadystatechange=function(){if(this.readyState==4 && this.status==200){var panel=document.getElementById('messages_panel');if(panel!=null)mcProcessMessages(this.responseText,panel);}};setTimeout(function(){xhttp.open('GET','/?getmessages',true);xhttp.send();},1000);}
// rebuilds #messages_panel from mcHistory when the messages page is (re-)injected by loadPage(); first merges the server-rendered entries already sitting in the panel into mcHistory (same dedupe as mcProcessMessages) so nothing the server just sent is lost, then renders the full remembered history in order
function mcRenderHistory(){var panel=document.getElementById('messages_panel');if(!panel)return;var els=panel.querySelectorAll('.message[data-id]');for(var i=0;i<els.length;i++){mcMergeEntry(els[i]);}var html='';for(var j=0;j<mcHistory.length;j++){html+=mcHistory[j].html;}panel.innerHTML=html.length>0?html:'<p>No messages available.</p>';if(typeof mcApplyTab==='function')mcApplyTab();}
// this function sends a parameter:value request to the backend
// TRK-01: bei Erfolg (returncode==0, die Seite wird hier NICHT neu geladen) den Warnhinweis
// "<id>_warn" live ein-/ausblenden -- generisch ueber param, damit kuenftige Switches denselben Mechanismus erben
// WIFI-OFF-01: switching WiFi off cuts this page off, so the page asks first; Cancel flips the switch back and posts nothing
// PWR-02: switching the low-power relay on turns WiFi off after the reboot, so the page asks first; No flips the switch back and posts nothing
function setvalue(param,value,refresh,done,lpok) {if(param=="lowpower"&&value=="on"&&!lpok){mcConfirm("Enable low-power relay?","WiFi will be switched off after the reboot. This web page will no longer be reachable. To switch low power off again, use the MeshCom app over Bluetooth or the serial console (--lowpower off).","Enable",function(){setvalue(param,value,refresh,done,true);},1,function(){var c=document.getElementById(param);if(c)c.checked=false;});return;}if(param=="wifi"&&value=="off"&&!lpok){mcConfirm("Switch WiFi off?","WiFi is switched off at once and stays off after a reboot. This web page will no longer be reachable over WiFi. Gateway, updates and all other network functions stop as well. To switch WiFi on again, use the MeshCom app over Bluetooth or the serial console (--wifi on).","Switch off",function(){setvalue(param,value,refresh,done,true);},1,function(){var c=document.getElementById(param);if(c)c.checked=true;});return;}fetch("/setparam/?"+param+"="+encodeURIComponent(value)).then(function(response){return response.json();}).then(function(jsonResponse){if(typeof done=="function")done(jsonResponse);var svReload=function(){loadPage(cpage,csender,false);};if(jsonResponse['returncode']==1)mcAlert("Not saved",jsonResponse['why']?"Value could not be set: "+jsonResponse['why']:"Value could not be set.",svReload);if(jsonResponse['returncode']==2)mcAlert("Not saved","Parameter unknown to node.",svReload);if(jsonResponse['returncode']==0){var w=document.getElementById(param+"_warn");if(w)w.style.display=(value=="on")?"":"none";var f=document.getElementById(param);if(f&&f.tagName=="INPUT"&&f.type!="checkbox"){if(f.type=="password"){f.value="";if(typeof jsonResponse.returnValue=="string")f.placeholder=jsonResponse.returnValue;}else f.defaultValue=f.value;}}if(jsonResponse['returncode']>2){loadPage(cpage,csender,false)}if(refresh)loadPage(cpage,csender,false);});}
// this function invokes a function call to the backend passing the function name and an optional parameter (e.g. sendpos)
function callfunction(functionname,functionparameter){fetch("/callfunction/?"+functionname+"="+functionparameter).then(function(response){return response.json();}).then(function (jsonResponse) {/*Nothing todo yet.*/})}
// OTA-BTN-01: "Reboot into OTA Updater" follows the node into Safeboot (status line #ota_st, no alert).
// S0 request; S1a 422 + why = refusal; S1b other answer = did not restart; S1c no answer (8 s) or dropped connection = restarting;
// S2 probe /ota/state every 2 s from drop+4 s; S3 JSON = Safeboot up -> /update; S4 the app scaffold (2xx HTML with "cpage=", the
// app answers an unknown path like /ota/state with it; or its 401 login refusal) = normal firmware again; S5 60 s silence.
// otaStale: an answer to a request started before the drop (or of an older click) never counts.
var otaS={g:0,drop:0,tm:0,pr:0,end:0};
var otaNav=function(u){location.href=u;};
function otaTxt(m){var e=document.getElementById('ota_st');if(e)e.textContent=m;}
function otaStale(g,t0){return g!=otaS.g||otaS.end||t0<otaS.drop;}
function otaStop(){clearTimeout(otaS.tm);clearTimeout(otaS.pr);otaS.tm=0;otaS.pr=0;}
function otaWhy(w){return w=='dio'?'The bootloader runs in DIO mode; the OTA updater would damage the settings. Flash the node once with the web flasher.':w=='nopart'?'This firmware has no OTA updater partition. Flash the node once with the web flasher.':w=='bootset'?'The OTA updater image is not valid. Flash the node once with the web flasher.':'The node refused to start the OTA updater.';}
function otaGo(){otaStop();var g=++otaS.g,t0=Date.now();otaS.drop=0;otaS.end=0;otaTxt('Restarting into the OTA updater ...');
otaS.tm=setTimeout(function(){otaDropped(g);},8000);
fetch('/callfunction/?otaupdate=').then(function(r){if(/*OTA-STALE*/otaStale(g,t0))return;otaStop();otaS.end=1;
if(r.status==422){r.json().then(function(j){otaTxt(otaWhy(j&&j.why));},function(){otaTxt(otaWhy(''));});}
else otaTxt('The node did not restart (HTTP '+r.status+')');},function(){if(g==otaS.g)otaDropped(g);});}
function otaDropped(g){if(g!=otaS.g||otaS.drop||otaS.end)return;otaStop();otaS.drop=Date.now();var d=otaS.drop;
otaTxt('Waiting for the OTA updater ... 0 s');otaS.pr=setTimeout(function(){otaProbe(g,d);},4000);}
function otaProbe(g,d){if(g!=otaS.g||otaS.end)return;var el=Date.now()-d;
if(el>=60000){otaS.end=1;otaStop();otaTxt("No answer. The OTA updater may have opened its own WLAN: connect to the node's access point and open http://192.168.4.1 (or the node's hostname).");return;}
otaTxt('Waiting for the OTA updater ... '+Math.floor(el/1000)+' s');otaS.pr=setTimeout(function(){otaProbe(g,d);},2000);
var t0=Date.now();
fetch('/ota/state',{cache:'no-store'}).then(function(r){return r.text().then(function(t){return{r:r,t:t};});}).then(function(a){
if(/*OTA-STALE*/otaStale(g,t0))return;var j=null;try{j=JSON.parse(a.t);}catch(e){}
if(a.r.ok&&j&&typeof j=='object'){otaS.end=1;otaStop();otaTxt('The OTA updater is up ...');otaNav('/update');return;}
if((a.r.ok&&a.t.indexOf('cpage=')>=0)||a.r.status==401){otaS.end=1;otaStop();otaTxt('The node started the normal firmware again, not the OTA updater. Check the serial log or use the web flasher.');}
},function(){});}
// CS-03: config restore. Lives here and not in the setup page, because the
// sub-pages are injected with innerHTML -- a <script> inside them never runs.
function uploadconfig(){var e=document.getElementById("cfgfile");if(!e||e.files.length==0){mcAlert("Restore","Choose a config file first.");return;}mcConfirm("Restore configuration?","Restore this configuration and reboot the node? Every current setting is replaced.","Restore and reboot",function(){uploadcfgGo(e);},1);}
function uploadcfgGo(e){var r=new FileReader();r.onload=function(){fetch("/config",{method:"POST",headers:{"Content-Type":"application/json"},body:r.result}).then(function(x){return x.text().then(function(t){var m=t.replace(/<[^>]*>/g," ").trim();if(x.ok){mcAlert("Restore","Config imported: "+m);}else{mcAlert("Restore failed","Import failed: "+m);}});}).catch(function(err){mcAlert("Restore failed","Upload failed: "+err);});};r.readAsText(e.files[0]);}
// CARDS-JS-BEGIN
// WEB-CARD-01: collapsible cards open / close; the open ones are kept per browser in localStorage ('mcCards',
// key "<page>:<card title>") and reopened by mcCardsApply(), which loadPage() calls after every fragment load
// (a refused or refreshing setvalue() reloads the page and used to close every card).
function mcCardKey(c){var l=c.querySelector('.cardlabel');return (typeof cpage!=='undefined'?cpage:'')+':'+(l?l.textContent.trim():'');}
function mcCardsGet(){try{var o=JSON.parse(localStorage.getItem('mcCards')||'{}');return (o&&typeof o==='object')?o:{};}catch(e){return {};}}
function mcCardExp(c){var t=c.querySelector('.cardtoggle');if(t)t.setAttribute('aria-expanded',c.classList.contains('cardopen')?'true':'false');}
function togglecard(element){var c=element.parentElement;c.classList.toggle("cardopen");mcCardExp(c);var o=mcCardsGet(),k=mcCardKey(c);if(c.classList.contains('cardopen'))o[k]=1;else delete o[k];try{localStorage.setItem('mcCards',JSON.stringify(o));}catch(e){}}
function mcCardsApply(){if(typeof posFrameInit=='function')posFrameInit();var o=mcCardsGet(),cs=document.querySelectorAll('#content_layer .collapsablecard');for(var i=0;i<cs.length;i++){if(o[mcCardKey(cs[i])])cs[i].classList.add('cardopen');mcCardExp(cs[i]);}if(typeof awxInit=='function')awxInit();}
// CARDS-JS-END
// Password cards of the Settings page (External Interfaces and Web login password), one parametric set for both: prefix 'ra' (node password, /rmpasswd) and 'wp' (web login password, /rmwebpwd).
// Ids <p>_pw, <p>_pw2 (repeat), <p>_clr, <p>_msg. Password only in the POST body, never in a URL. Clear needs a second tap within 4 s.
// PW-JS-BEGIN
var pwA={ra:0,wp:0},pwT={ra:0,wp:0},pwPhT={ra:['New password','Repeat'],wp:['New web password','Repeat']};
// a set password shows as the grey placeholder ***** in both fields (the fields stay empty, ***** can never be saved); none set: the field names
function pwPh(p,s){var a=rmEl(p+'_pw'),b=rmEl(p+'_pw2');if(a)a.placeholder=s?'*****':pwPhT[p][0];if(b)b.placeholder=s?'*****':pwPhT[p][1];}
function pwM(p,t,b){var e=rmEl(p+'_msg');if(e){e.textContent=t;e.style.color=b?'var(--mcred)':'';}}
function pwX(p,e,t){pwM(p,e===0?'Log in again to change these settings.':t,1);}
function pwDis(p,m){clearTimeout(pwT[p]);pwA[p]=0;var b=rmEl(p+'_clr');if(b)b.textContent='Clear';if(m)pwM(p,'');}
function pwP(p,u,b,t,k){rmPost(u,b).then(rmJson).then(function(j){var o=!!(j&&j.ok);if(o)pwM(p,t);else pwM(p,rmErrText(j),1);k(o);}).catch(function(e){pwX(p,e,'The node did not answer. Try again.');});}
function pwSet(p,u,pr,t,k){var i=rmEl(p+'_pw'),r=rmEl(p+'_pw2'),v=i.value,e=pr(v);pwDis(p);
if(!v&&(!r||!r.value)){pwM(p,'Nothing to set.');return;}
if(!e&&r&&v!=r.value)e='The two entries do not match.';
if(e){pwM(p,e,1);return;}i.value='';if(r)r.value='';pwP(p,u,'act=set&pw='+rmEnc(v),t,k);}
function pwClr(p,u,q,t,k){if(!pwA[p]){pwA[p]=1;rmEl(p+'_clr').textContent='Really? tap again';pwM(p,q);pwT[p]=setTimeout(function(){pwDis(p,1);},4000);return;}
pwDis(p);pwP(p,u,'act=clear',t,k);}
// PW-JS-END
// External Interfaces card of the Settings page (sub_page_setup()): scripts of sub-pages never run, so the logic lives here;
// loadPage() calls raSt() after the setup fragment is in.
// RA-JS-BEGIN
var raPw=null;
function raSt(){fetch('/rmstatus').then(rmJson).then(function(j){var o=rmEl('ra_on');if(!o)return;o.checked=!!j.on;o.disabled=!j.pw&&!j.on;raPw=!!j.pw;pwPh('ra',raPw);kissSync();
rmEl('ra_hint').textContent=j.pw?'':'Set a password first, then switch remote management on.';
var lm=rmEl('ra_msg'),lk=lm&&/^A sender is blocked/.test(lm.textContent);if(j.lock&&(!lm||!lm.textContent||lk))pwM('ra','A sender is blocked for '+(j.lockS||1)+' s after wrong attempts.',1);else if(!j.lock&&lk)pwM('ra','');})
.catch(function(e){pwX('ra',e,'Could not read the state of this node. Reload the page.');});}
function raSet(){pwSet('ra','/rmpasswd',rmPwProblem,'Password set.',raSt);}
function raClr(){pwClr('ra','/rmpasswd','Clear the password? Remote management will be switched off.','Password cleared. Remote management is off.',raSt);}
function raOn(){var o=rmEl('ra_on'),v=o.checked?'on':'off';o.disabled=true;fetch('/setparam/?rm='+v).then(rmJson).then(function(j){var k=j&&j.returncode==0;
pwM('ra',k?'Remote management is '+v+'.':'Could not change it. Is a password set?',!k);raSt();})
.catch(function(e){pwX('ra',e,'The node did not answer. Try again.');raSt();});}
// RA-JS-END
// KISS card and Via row of the Settings page (WEB-UI-02). The server renders the first state, this keeps it in sync:
// kiss off greys kisstx/kissmeta/kissauth; kissauth also needs a node password (raPw, from /rmstatus via raSt(); hint #kissauth_pw while none).
// Via: a switch plus the input #viacall; off dims the input (class dim + aria-disabled, never disabled: it must stay typeable), on with an empty input is refused here (no request), the switch goes back off and #viacall gets the focus.
// KISS-JS-BEGIN
function kissSync(){var k=rmEl('kiss');if(k){var on=k.checked;['kisstx','kissmeta'].forEach(function(n){var e=rmEl(n);if(e)e.disabled=!on;});
var a=rmEl('kissauth');if(a&&(raPw!==null||!on)){a.disabled=!on||raPw===false;if(a.disabled&&raPw===false)a.checked=false;}}
var h=rmEl('kissauth_pw');if(h&&raPw!==null)h.hidden=raPw;}
function viaSync(){var v=rmEl('via'),c=rmEl('viacall');if(v&&c){c.classList.toggle('dim',!v.checked);c.setAttribute('aria-disabled',v.checked?'false':'true');}}
document.addEventListener('change',function(ev){var t=ev.target;if(!t||!t.id)return;
var c=rmEl('viacall');
if(t.id=='via'&&t.checked&&c&&!c.value.trim()){ev.stopImmediatePropagation();t.checked=false;viaSync();mcAlert('Via call sign missing','Enter a via call sign first, then switch Via on.',function(){c.focus();});return;}
if(t.id=='via')viaSync();if(t.id=='kiss')kissSync();},true);
// KISS-JS-END
// T-Deck display theme buttons of the Settings page (TD-THEME-01 W3): one /setparam/?tdecktheme=auto|dark|light, no reload (tdPut/tdMark2 below).
// WEB-TD-01: the page time (#mc_clock, data-epoch = node local date/time as UTC seconds) advances once a second from performance.now(),
// not from the PC clock. A new render (new data-epoch) re-syncs; no #mc_clock (node without valid time) = nothing ticks.
// mcClockTick() also runs right after each page render (loadPage) and at load, so t0 is the render, not the first interval tick.
// Sleep guard: performance.now() may pause while the PC sleeps. Date.now() is used ONLY to notice that (its delta since the sync vs the
// performance.now() delta, > 2 s apart): the clock then stops (the shown text is never advanced from a doubtful base), is dimmed, and is
// re-synced from a fresh render of the info page (GET ?page=info, never the current page: ?page=spectrum would start a radio scan;
// only the data-epoch is taken from it, the page itself is not replaced,
// so form input stays). If the node does not answer it stays stopped and dimmed and retries every 30 s. The PC clock never sets the shown time.
// Known limit (DST): the zone label (CET/CEST) and the offset are those of the last render. A page left open across a DST switch is 1 h
// off until the next render (reload or page change); the node's own offset is not known to JS.
// CLOCK-JS-BEGIN
var mcClk={e:null,b:0,t0:0,w0:0,stale:null};
function mcClockText(s){var d=new Date(s*1000),z=function(n){return(n<10?'0':'')+n;};
return d.getUTCFullYear()+'-'+z(d.getUTCMonth()+1)+'-'+z(d.getUTCDate())+'\u00a0'+z(d.getUTCHours())+':'+z(d.getUTCMinutes())+':'+z(d.getUTCSeconds());}
function mcClockStale(el,e){mcClk.stale=e;el.style.opacity='.5';
var back=function(){setTimeout(function(){if(mcClk.stale===e){mcClk.stale=null;mcClockTick();}},30000);};
fetch('?page=info').then(function(r){return r.text();}).then(function(t){var m=/id="mc_clock" data-epoch="(\d+)"/.exec(t),c=document.getElementById('mc_clock');
if(m&&c&&c.getAttribute('data-epoch')===e){c.setAttribute('data-epoch',m[1]);c.style.opacity='';mcClk.stale=null;mcClockTick();}else back();}).catch(back);}
function mcClockTick(){var el=document.getElementById('mc_clock');if(!el)return;var e=el.getAttribute('data-epoch'),n=window.performance.now();
if(e!==mcClk.e){mcClk.e=e;mcClk.b=parseInt(e,10);mcClk.t0=n;mcClk.w0=Date.now();mcClk.stale=null;el.style.opacity='';}
if(isNaN(mcClk.b)||e===mcClk.stale)return;
if(Math.abs((Date.now()-mcClk.w0)-(n-mcClk.t0))>2000){mcClockStale(el,e);return;}
var t=mcClockText(mcClk.b+Math.floor((n-mcClk.t0)/1000));if(el.textContent!==t)el.textContent=t;}
setInterval(mcClockTick,1000);
document.addEventListener('DOMContentLoaded',mcClockTick);
document.addEventListener('visibilitychange',function(){if(document.visibilityState!=='hidden')mcClockTick();});
// CLOCK-JS-END
// WEB-LOOK-01: look of this web page only (theme Auto|Light|Dark, font size S|M|L), kept per browser in localStorage.
// Auto removes the attribute (follows the OS); mc.css reads data-theme / data-font on <html>. Runs at load, in the head, before first paint.
// WEBLOOK-JS-BEGIN
function mcLookGet(k){try{return localStorage.getItem(k);}catch(e){return null;}}
function mcLookApply(){var h=document.documentElement,t=mcLookGet('mcTheme'),f=mcLookGet('mcFont');
if(t==='light'||t==='dark')h.setAttribute('data-theme',t);else h.removeAttribute('data-theme');
if(f==='s'||f==='l')h.setAttribute('data-font',f);else h.removeAttribute('data-font');}
function mcLookMark(){var g={mcTheme:['theme',['auto','light','dark'],'auto'],mcFont:['font',['s','m','l'],'m']};
Object.keys(g).forEach(function(k){var cur=mcLookGet(k)||g[k][2];if(g[k][1].indexOf(cur)<0)cur=g[k][2];
g[k][1].forEach(function(n){var b=document.getElementById('weblook_'+g[k][0]+'_'+n);if(b){var on=n===cur;b.setAttribute('aria-pressed',on?'true':'false');b.classList.toggle('mctab-on',on);}});});}
function mcLookSet(k,v){try{if(v==='auto'||v==='m')localStorage.removeItem(k);else localStorage.setItem(k,v);}catch(e){}mcLookApply();mcLookMark();}
mcLookApply();
// WEBLOOK-JS-END
// T-Deck theme / font size / display mode / brightness of the Settings page (WEB-TD-01): /setparam/?tdecktheme=auto|dark|light, tdchatfont=s|m|l, tdbldisp=auto|light|dark, tdblbright=1..16.
// TD2-JS-BEGIN
function tdMark2(g,names,v){names.forEach(function(n){var b=document.getElementById(g+'_'+n);if(b){var on=n==v;b.setAttribute('aria-pressed',on?'true':'false');b.classList.toggle('mctab-on',on);}});}
function tdPut(k,v,ok){fetch('/setparam/?'+k+'='+encodeURIComponent(v)).then(function(r){return r.json();}).then(function(j){if(j&&j.returncode==0)ok(j);else mcAlert('Not saved','The T-Deck setting could not be set.');}).catch(function(){mcAlert('No answer','The node did not answer. Try again.');});}
function tdTheme(v){tdPut('tdecktheme',v,function(){tdMark2('tdtheme',['auto','dark','light'],v);});}
function tdFont(v){tdPut('tdchatfont',v,function(){tdMark2('tdfont',['s','m','l'],v);});}
function tdDisp(v){tdPut('tdbldisp',v,function(j){tdMark2('tddisp',['auto','light','dark'],v);var s=document.getElementById('tdbright'),o=document.getElementById('tdbright_val');if(s&&j&&j.tdbldisp!==undefined){var l=parseInt(String(j.tdbldisp).split(':')[1],10);if(l>0){s.value=l;if(o)o.textContent=l;}}});}
function tdBright(v){var o=document.getElementById('tdbright_val');if(o)o.textContent=v;tdPut('tdblbright',v,function(){});}
// TD2-JS-END
// Web login password card (WEB-PWD-01): the login of this web GUI, NOT the node password of External Interfaces. Body only, never a URL.
// WP-JS-BEGIN
function wpProblem(p){return !p.length?'Enter a password.':p.length>19?'The web password can be at most 19 characters.':/[^\x20-\x7e]/.test(p)?'Use only plain letters, digits and symbols (no umlauts or special characters).':(p.charAt(0)==' '||p.charAt(p.length-1)==' ')?'The password must not start or end with a space.':p=='none'?'The word none is reserved. Choose another one.':'';}
function wpDone(ok){return function(o){if(o){pwPh('wp',ok=='set');if(ok=='set')setTimeout(function(){location.reload();},1500);}};}
function wpSet(){pwSet('wp','/rmwebpwd',wpProblem,'Web password set. You are logged out, log in again.',wpDone('set'));}
function wpClr(){pwClr('wp','/rmwebpwd','Clear the web password? Everyone on the network can then open this page.','Web password cleared. This page is now open without a login.',wpDone('not set'));}
// WP-JS-END
// WQ-01: LoRa Queue panel on the rxlog page. rxlog is fetched by loadPage()
// and injected with innerHTML, which never runs a <script> tag it carries,
// so the rendering logic has to live here in the scaffold instead and be
// invoked from loadPage() after each fragment swap (that covers both the
// initial page load and the 30s autorefresh). The fragment itself only
// emits an empty #mcq div carrying data-* attributes; all markup below is
// built from those. JS strings use single quotes and HTML attribute
// values are written unquoted (none of them ever contain a space) so
// nothing here needs quote-escaping in the C string literals.
var mcQueueOpen=true;
function mcQueueToggle(btn){mcQueueOpen=!mcQueueOpen;var b=document.getElementById('mcq');if(b)b.hidden=!mcQueueOpen;if(btn)btn.textContent=mcQueueOpen?'hide':'show';}
function mcRenderQueue(){
var d=document.getElementById('mcq');
if(!d)return;
var p=[0,0,0,0,0,0];
var w=[0,0,0,0,0,0];
for(var i=1;i<=5;i++){p[i]=parseInt(d.getAttribute('data-p'+i))||0;w[i]=parseInt(d.getAttribute('data-w'+i))||0;}
var w0=parseInt(d.getAttribute('data-w0'))||0;
var ring=parseInt(d.getAttribute('data-ring'))||0;
var used=parseInt(d.getAttribute('data-p0'))||0;
var bp=parseInt(d.getAttribute('data-bp'))||0;
var bpname=d.getAttribute('data-bpname')||'';
var qrs=parseInt(d.getAttribute('data-qrs'))||0;
var qrsf=parseInt(d.getAttribute('data-qrsf'))||qrs;
var qrt=parseInt(d.getAttribute('data-qrt'))||0;
var win=parseInt(d.getAttribute('data-win'))||0;
var rx=parseInt(d.getAttribute('data-rx'))||0;
var tx=parseInt(d.getAttribute('data-tx'))||0;
var intv=parseInt(d.getAttribute('data-int'))||300;
var newid=parseInt(d.getAttribute('data-newid'))||0;
var dup=parseInt(d.getAttribute('data-dup'))||0;
var dwin=parseInt(d.getAttribute('data-dwin'))||0;
var age=parseInt(d.getAttribute('data-age'))||0;
var empty=ring-used;
if(empty<0)empty=0;
var qrsPct=ring>0?(qrs/ring*100):0;
var qrsfPct=ring>0?(qrsf/ring*100):0;
var qrtPct=ring>0?(qrt/ring*100):0;
var colors=['var(--mcred)','var(--mcp2)','var(--mcp3)','var(--mcp4)','var(--mcp5)'];
var names=['crit','high','normal','low','bg'];
var html='';
html+='<div class=font-bold>TX queue</div>';
html+='<div class=mcq-barwrap><div class=mcq-bar>';
for(var pr=1;pr<=5;pr++){var wn=Math.min(w[pr],p[pr]);for(var c=0;c<p[pr]-wn;c++){html+='<div class=mcq-cell style=background:'+colors[pr-1]+'></div>';}for(var cw=0;cw<wn;cw++){html+='<div class=mcq-cell-wait style=border-color:'+colors[pr-1]+'></div>';}}
for(var c2=0;c2<empty;c2++){html+='<div class=mcq-cell-empty></div>';}
html+='</div>';
html+='<div class=mcq-tick-faint style=left:'+qrsPct+'%></div>';
html+='<div class=mcq-tick style=left:'+qrsfPct+'%></div>';
html+='<div class=mcq-tick style=left:'+qrtPct+'%></div>';
html+='</div>';
html+='<div class=mcq-ticklabels>';
html+='<span class=font-small style=position:absolute;left:'+qrsfPct+'%;transform:translateX(-50%)>QRS</span>';
html+='<span class=font-small style=position:absolute;left:'+qrtPct+'%;transform:translateX(-50%)>QRT</span>';
html+='</div>';
html+='<div class=mcq-legend>'+used+'/'+ring+' queued&nbsp;|&nbsp;';
for(var pr2=1;pr2<=5;pr2++){html+='<span class=mcq-swatch style=background:'+colors[pr2-1]+'></span>'+names[pr2-1]+' '+p[pr2]+' ';}
if(w0>0){html=html.replace(/ +$/,'')+', '+w0+' waiting for ACK';}
html+='</div>';
var bpcolor=(bp==0)?'var(--mcok)':((bp==1)?'var(--mcsw2)':'var(--mcred)');
var bptxt=(bp==0)?'accepted':((bp==1)?'slow down':'refused');
html+='<div class=font-bold>Your messages: <span style=color:'+bpcolor+'>'+bptxt+'</span></div>';
var drop=parseInt(d.getAttribute('data-drop'))||0;
var iv=intv*1000;
html+='<div class=font-bold>Queue: '+used+'/'+ring+' queued'+(win?', '+drop+' dropped in the last '+Math.round(intv/60)+' min, TX '+(tx/iv*100).toFixed(1)+' % / RX '+(rx/iv*100).toFixed(1)+' %':'')+'</div>';
html+='<div class=font-small>(QRS forecast at&nbsp;'+qrsf+' for your next msgs, line&nbsp;&ge;'+qrs+', QRT at&nbsp;&ge;'+qrt+' of '+ring+')</div>';
if(win==0){
html+='<div class=font-bold>Dedup window: n/a (no completed 5-min window yet)</div>';
}else if(dwin==0){
html+='<div class=font-bold>Dedup window: n/a (no new ids in the last window)</div>';
}else{
var dwc=(dwin<40||dwin>48)?'var(--mcsw2)':'inherit';
html+='<div class=font-bold>Dedup window:&nbsp;&asymp;<span style=color:'+dwc+'>'+dwin+'</span> min</div>';
html+='<div class=font-small>('+newid+' new ids, '+dup+' dups in last '+Math.round(intv/60)+' min; safe corridor 40-48 min)</div>';
}
html+='<div class=font-bold>Channel utilisation (last 5 min)</div>';
if(win==0){
html+='<div class=font-small>n/a</div>';
}else{
var rxPct=rx/(intv*1000)*100;if(rxPct>100)rxPct=100;
var txPct=tx/(intv*1000)*100;if(txPct>100)txPct=100;
var totPct=(rx+tx)/(intv*1000)*100;if(totPct>100)totPct=100;
html+='<div class=mcq-util-row><span class=mcq-util-label>rx '+rxPct.toFixed(1)+'%</span><div class=mcq-util-track><div style=height:100%;width:'+rxPct+'%;background:#3B7DD8></div></div></div>';
html+='<div class=mcq-util-row><span class=mcq-util-label>tx '+txPct.toFixed(1)+'%</span><div class=mcq-util-track><div style=height:100%;width:'+txPct+'%;background:var(--mcred)></div></div></div>';
html+='<div class=font-small>total '+totPct.toFixed(1)+'% ('+age+' s ago)</div>';
}
d.innerHTML=html;
var btn=document.getElementById('mcqtogglebtn');
d.hidden=!mcQueueOpen;
if(btn)btn.textContent=mcQueueOpen?'hide':'show';
}
// Pins page (sub_page_pins()): live view and switches of the board LED, the charge LED and the MCP23017 pins.
// Sub-pages are injected with innerHTML, so the logic lives here; loadPage() calls pinsInit() when the page is in and
// pinsLeave() before the next page. GET /pinstatus every 5 s only while the page is shown; the answer is the node's
// cached state (see src/pin_status_json.h), an input level can be ~5 s old. A failed poll keeps the last table; HTTP 401 (session over) stops the polling and says so.
// Switches use /setparam/ (boardled, chargeled, mcpout<P>, mcpio<P>, mcpname<P>, mcpclear): fetch() carries X-MC through the wrapper above.
// Names are user text: only ever put into value/textContent, never into HTML.
// PINS-JS-BEGIN
var pnT=0,pnG=0,pnOn=false,pnBusy=false,pnRows={},pnAsg={},pnAsgOk={},pnAsgAny=false,pnAsgKnown=false,pnHw=false,pnGp={},pnGpAny=false,pnGpKnown=false;
var pnLoginNote='Session expired: reload this page and log in again.';
function pnBytes(s){var n=0;for(var i=0;i<s.length;i++){var c=s.charCodeAt(i);if(c<128)n++;else if(c<2048)n+=2;else if(c>=55296&&c<56320){n+=4;i++;}else n+=3;}return n;}
function pnCut(s){while(s.length&&pnBytes(s)>15){var k=s.length-1;if(k>0&&s.charCodeAt(k)>=56320&&s.charCodeAt(k)<57344&&s.charCodeAt(k-1)>=55296&&s.charCodeAt(k-1)<56320)k--;s=s.slice(0,k);}return s;}
function pnEl(i){return document.getElementById(i);}
function pnTxt(i,t){var e=pnEl(i);if(e)e.textContent=t;}
function pnArm(){clearTimeout(pnT);pnT=0;if(pnOn)pnT=setTimeout(pnPoll,5000);}
function pnPoll(){
if(!pnOn)return;
pnT=0;
if(pnBusy||document.visibilityState==='hidden'){pnArm();return;}
var g=pnG;pnBusy=true;
fetch('/pinstatus').then(function(r){if(r.status==401)return null;if(!r.ok)throw 0;return r.json();}).then(function(j){
if(g!=pnG)return;
if(!j){pnBusy=false;pnTxt('pn_note',pnLoginNote);return;}
pnRender(j);pnTxt('pn_note','');pnAssign(g);
}).catch(function(){
if(g!=pnG)return;pnBusy=false;pnTxt('pn_note','Stale: the node did not answer, showing the last values.');pnArm();
});
}
function pinsInit(){pinsLeave();pnOn=true;pnG++;pnMcpClr();pnPoll();}
// MCP23017 "clear all" (was the MCP page): confirm first, then mcpclear (the node runs --setio clear); the button is server markup, bound here by id
function pnMcpClr(){var b=pnEl('pn_mcpclr');if(b)b.onclick=function(){mcConfirm('Clear MCP23017 pins?','Clear all MCP23017 pin settings (names, directions, outputs)? This cannot be undone.','Clear all',function(){pnSet('mcpclear','on');},1);};}
function pinsLeave(){pnOn=false;pnG++;clearTimeout(pnT);pnT=0;pnBusy=false;pnRows={};pnAsg={};pnAsgOk={};pnAsgAny=false;pnAsgKnown=false;pnHw=false;pnGp={};pnGpAny=false;pnGpKnown=false;}
function pnSet(param,val,refuse){
fetch('/setparam/?'+param+'='+encodeURIComponent(val)).then(function(r){if(r.status==401)return null;return r.json();}).then(function(j){
if(!j){pnTxt('pn_msg',pnLoginNote);return;}
pnTxt('pn_msg',(j.returncode===0||refuse)?'':(j.returncode==2?'The node does not know this setting.':'The node refused the change.'));
if(refuse)refuse(j.returncode===0?'Saved.':(j.returncode==2?'The node does not know this setting.':'Refused by pin policy.'));
if(pnOn){clearTimeout(pnT);pnT=0;pnPoll();}
}).catch(function(){if(!refuse)pnTxt('pn_msg','The request failed.');if(refuse)refuse('The request failed.');});
}
// "No switchable outputs" only when there is neither an LED / MCP pin nor an assignment row; undecided until /pinassign answered once.
function pnNone(){var e=pnEl('pn_none');if(e)e.hidden=!pnAsgKnown||!pnGpKnown||pnHw||pnAsgAny||pnGpAny;}
// Pin assignments (GET /pinassign, src/pin_assign_json.h): 1-Wire, button, analog, anemometer. Writes use the same setparam names as the Setup page.
var pnAsgName={ow:'1-Wire',btn:'Button',an:'Analog',wind:'Anemometer',buz:'Buzzer',bled:'Beep LED'};
// the "ok" mask is 0x + 16 hex digits (64 bits do not fit a JS number): bit n is digit 17-floor(n/4), bit n%4
// the button also takes 99 = "no button" (not a bit of the mask): the setter accepts it always
function pnPinOk(ok,n,id){if(id=='btn'&&n==99)return true;if(typeof ok!='string'||ok.length!=18)return true;if(n<0||n>63)return false;var d=parseInt(ok.charAt(17-(n>>2)),16);return !isNaN(d)&&((d>>(n&3))&1)==1;}
function pnAsgRow(f){
var r=pnAsg[f.id];if(r)return r;
var tr=document.createElement('tr'),th=document.createElement('th'),tp=document.createElement('td'),td=document.createElement('td'),te=document.createElement('td'),tn=document.createElement('td');
th.scope='row';th.textContent=pnAsgName[f.id]||f.id;
var inp=document.createElement('input');inp.type='text';inp.inputMode='numeric';inp.maxLength=3;inp.size=4;inp.setAttribute('aria-label','Pin of '+(pnAsgName[f.id]||f.id));
inp.oninput=function(){inp.setAttribute('data-dirty','1');};
var note=document.createElement('span'),hint=document.createElement('span'),msg=document.createElement('span');
hint.id='pn_asg_h_'+f.id;hint.className='font-small';inp.setAttribute('aria-describedby',hint.id);
msg.setAttribute('role','status');
var sb=pnOkBtn(function(){
inp.removeAttribute('data-dirty');msg.textContent='';
var t=inp.value.trim();
if(!/^[0-9]{1,3}$/.test(t)){msg.textContent='Enter a pin number.';return;}
var v=parseInt(t,10);
if(!pnPinOk(pnAsgOk[f.id],v,f.id)){msg.textContent='Refused by pin policy.';return;}
pnSet(f.param,v,function(m){msg.textContent=m;});
});
sb.setAttribute('aria-label','Set the pin of '+(pnAsgName[f.id]||f.id));
tp.appendChild(pnInline(inp,sb));tn.appendChild(note);tn.appendChild(document.createTextNode(' '));tn.appendChild(hint);tn.appendChild(document.createTextNode(' '));tn.appendChild(msg);
tr.appendChild(th);tr.appendChild(tp);tr.appendChild(td);tr.appendChild(te);tr.appendChild(tn);
pnEl('pn_asg_body').appendChild(tr);
r=pnAsg[f.id]={inp:inp,sb:sb,def:td,eff:te,note:note,hint:hint};return r;
}
function pnAsgRender(j){
var fs=j.fn||[];
pnAsgAny=false;for(var q=0;q<fs.length;q++)if(fs[q].avail)pnAsgAny=true;
pnAsgKnown=true;pnNone();
var e=pnEl('pn_asg');if(e)e.hidden=!fs.length;
e=pnEl('pn_asg_hint');if(e)e.hidden=!fs.length;
for(var i=0;i<fs.length;i++){
var f=fs[i],r=pnAsgRow(f);pnAsgOk[f.id]=f.ok;
if(!f.avail){r.inp.value='';r.inp.disabled=true;r.sb.hidden=true;r.def.textContent='';r.eff.textContent='';r.note.textContent='not on this board';r.hint.textContent='';continue;}
r.inp.disabled=false;r.sb.hidden=false;
var un=f.id=='an'&&(f.pin==0||f.pin>=99);r.inp.placeholder=un?'unset':'';
if(!r.inp.getAttribute('data-dirty')&&document.activeElement!==r.inp)r.inp.value=un?'':f.pin;
r.def.textContent=f.def>=0?f.def:'none';
r.eff.textContent=f.eff>=0?f.eff:'none';
r.note.textContent=(f.on?'on':'off')+', '+(f.restart?'a change applies after a restart':'a change applies at once');
// 0 only where the setter takes it; 99 only for the button
var h=[];if(pnPinOk(f.ok,0,f.id))h.push(f.id=='wind'||f.id=='buz'||f.id=='bled'?'0 = off':'0 = board default');if(f.id=='btn')h.push('99 = no button');
r.hint.textContent=h.length?'('+h.join(', ')+')':'';
}
}
// Chained after the /pinstatus answer: one connection at a time (W5100S sockets). pnBusy stays set until it is done.
function pnAssign(g){
fetch('/pinassign').then(function(r){if(!r.ok)throw 0;return r.json();}).then(function(j){
if(g!=pnG)return;pnAsgRender(j);pnGpio(g);
}).catch(function(){
if(g!=pnG)return;pnAsgKnown=true;pnNone();pnGpio(g);
});
}
// Free GPIO (GET /gpiostatus, src/gpio_status_json.h): chained after /pinassign, the last link of the chain (pnBusy ends here).
// A failed answer keeps the rows. The master is switched by /setparam/?gpioctl=on|off (X-MC), the pins by /setparam/?gpio<N>=on|off|in|release.
var pnGpOwn={ow:'1-Wire',btn:'Button',an:'Analog',wind:'Anemometer',buz:'Buzzer',bled:'Beep LED',led:'Board LED',fn:'a function'};
var pnGpOps=['on','off','in','release'];
function pnGpRow(pin){
var r=pnGp[pin];if(r)return r;
var tr=document.createElement('tr'),th=document.createElement('th'),to=document.createElement('td'),td=document.createElement('td'),tl=document.createElement('td'),ts=document.createElement('td');
th.scope='row';th.textContent=pin;
var msg=document.createElement('span'),bs={};
msg.setAttribute('role','status');
pnGpOps.forEach(function(op){
var b=pnBtn(op,function(){msg.textContent='';pnSet('gpio'+pin,op,function(m){msg.textContent=m=='Saved.'?'':(m=='Refused by pin policy.'?'Refused: GPIO control is off or the pin is in use.':m);});},'mctab mcledbtn');
b.setAttribute('aria-label','GPIO '+pin+' '+op);b.setAttribute('aria-pressed','false');bs[op]=b;ts.appendChild(b);
});
ts.appendChild(document.createTextNode(' '));ts.appendChild(msg);
tr.appendChild(th);tr.appendChild(to);tr.appendChild(td);tr.appendChild(tl);tr.appendChild(ts);
pnEl('pn_gpio_body').appendChild(tr);
r=pnGp[pin]={tr:tr,own:to,dir:td,lvl:tl,bs:bs,msg:msg};return r;
}
function pnGpioRender(j){
var ps=j.pins||[],seen={};
pnGpAny=!!j.avail&&ps.length>0;pnGpKnown=true;pnNone();
var e=pnEl('pn_gpio');if(e)e.hidden=!pnGpAny;
e=pnEl('pn_gpio_off');if(e)e.hidden=!pnGpAny||!!j.master;
e=pnEl('pn_gpioctl');if(e)e.hidden=!j.avail;
for(var m=0;m<2;m++){var mo=m?'on':'off',mb=pnEl('pn_gpioctl_'+mo),mon=(mo=='on')==!!j.master;if(mb){mb.setAttribute('aria-pressed',mon?'true':'false');mb.classList.toggle('mctab-on',mon);}}
for(var i=0;i<ps.length&&pnGpAny;i++){
var p=ps[i],r=pnGpRow(p.pin);seen[p.pin]=1;
r.own.textContent=p.own?(pnGpOwn[p.own]||p.own):'free';
r.dir.textContent=p.dir;
r.lvl.textContent=p.lvl==1?'HIGH':p.lvl==0?'LOW':'-';
var sw=!!j.master&&!p.own;
for(var k=0;k<pnGpOps.length;k++){
var op=pnGpOps[k],b=r.bs[op],on=(op=='on'&&p.dir=='out'&&p.lvl==1)||(op=='off'&&p.dir=='out'&&p.lvl==0)||(op=='in'&&p.dir=='in');
b.hidden=!sw;b.setAttribute('aria-pressed',on?'true':'false');b.classList.toggle('mctab-on',on);
}
}
for(var q in pnGp)if(!seen[q]){var o=pnGp[q];if(o.tr.parentNode)o.tr.parentNode.removeChild(o.tr);delete pnGp[q];}
}
function pnGpio(g){
fetch('/gpiostatus').then(function(r){if(!r.ok)throw 0;return r.json();}).then(function(j){
if(g!=pnG)return;pnBusy=false;pnGpioRender(j);pnArm();
}).catch(function(){
if(g!=pnG)return;pnBusy=false;pnGpKnown=true;pnNone();pnArm();
});
}
function pinsLed(m){pnSet('boardled',m);}
function pinsGpioCtl(m){pnSet('gpioctl',m);}
function pinsChg(m){pnSet('chargeled',m=='auto'?'on':'off');}
function pnBtn(txt,fn,cls){var b=document.createElement('button');b.type='button';b.className=cls||'mctab';b.textContent=txt;b.onclick=fn;return b;}
// WEB-PINS-01: input plus checkmark button on one line, as on the Settings page
function pnOkBtn(fn){var b=document.createElement('button');b.type='button';var i=document.createElement('i');i.className='btncheckmark';b.appendChild(i);b.onclick=fn;return b;}
function pnInline(inp,btn){var g=document.createElement('span');g.className='mcinline';g.appendChild(inp);g.appendChild(btn);return g;}
// maxLength counts characters; the store takes 15 bytes, so pnCut() caps by UTF-8 bytes
function pnRow(id){
var r=pnRows[id];if(r)return r;
var tr=document.createElement('tr'),th=document.createElement('th'),tn=document.createElement('td'),td=document.createElement('td'),tl=document.createElement('td');
th.scope='row';th.textContent=id;
var inp=document.createElement('input');inp.type='text';inp.maxLength=15;inp.setAttribute('aria-label','Name of pin '+id);
inp.oninput=function(){var v=pnCut(inp.value);if(v!=inp.value)inp.value=v;inp.setAttribute('data-dirty','1');};
var sb=pnOkBtn(function(){inp.removeAttribute('data-dirty');pnSet('mcpname'+id,pnCut(inp.value));});
sb.setAttribute('aria-label','Set the name of pin '+id);
tn.appendChild(pnInline(inp,sb));
var db=pnBtn('',function(){pnSet('mcpio'+id,db.getAttribute('data-d')=='out'?'in':'out');},'mctab mcledbtn');
td.appendChild(db);
var lb=pnBtn('',function(){pnSet('mcpout'+id,lb.getAttribute('aria-pressed')=='true'?'off':'on');},'mctab mcledbtn');
var lt=document.createElement('span');
tl.appendChild(lb);tl.appendChild(lt);
tr.appendChild(th);tr.appendChild(tn);tr.appendChild(td);tr.appendChild(tl);
pnEl('pn_body').appendChild(tr);
r=pnRows[id]={inp:inp,db:db,lb:lb,lt:lt};return r;
}
function pnRender(j){
var l=j.led||{},c=j.chg||{},m=j.mcp||{},ms=['off','flash','steady'];
var e=pnEl('pn_led');if(e)e.hidden=!l.fitted;
if(l.fitted){
for(var i=0;i<3;i++){var b=pnEl('pn_led_'+ms[i]);if(b){var on=l.mode==ms[i];b.setAttribute('aria-pressed',on?'true':'false');b.classList.toggle('mctab-on',on);b.disabled=!!l.busy;}}
pnTxt('pn_led_st','Now: '+l.state+(l.busy?' (pin busy: OneWire owns the pad)':'')+(l.rm?' (held by a remote command: '+l.rm+')':''));
}
e=pnEl('pn_chg');if(e)e.hidden=!c.fitted;
if(c.fitted){
var cm=['off','auto'];
for(var q=0;q<2;q++){var cb=pnEl('pn_chg_'+cm[q]);if(cb){var con=c.mode==cm[q];cb.setAttribute('aria-pressed',con?'true':'false');cb.classList.toggle('mctab-on',con);}}
}
if(c.fitted)pnTxt('pn_chg_st',c.eff+(c.rm?' (remote override, console setting: '+c.mode+')':' (console setting)'));
e=pnEl('pn_mcp');if(e)e.hidden=!m.present;
pnHw=!!(l.fitted||c.fitted||m.present);pnNone();
if(!m.present)return;
var ps=m.pins||[];
for(var k=0;k<ps.length;k++){
var p=ps[k],r=pnRow(p.id),o=p.d=='out';
if(!r.inp.getAttribute('data-dirty')&&document.activeElement!==r.inp)r.inp.value=p.n;
r.db.textContent=p.d;r.db.setAttribute('data-d',p.d);r.db.setAttribute('aria-label','Pin '+p.id+' is an '+(o?'output':'input')+', switch direction');
r.lb.hidden=!o;r.lt.hidden=o;
if(o){var hi=p.l==1;r.lb.textContent=hi?'HIGH':'LOW';r.lb.setAttribute('aria-pressed',hi?'true':'false');r.lb.classList.toggle('mctab-on',hi);r.lb.setAttribute('aria-label','Pin '+p.id+' output is '+(hi?'high':'low')+', switch');}
else r.lt.textContent=p.l==1?'HIGH':'LOW';
}
}
// PINS-JS-END
// NBR-FIT-JS-BEGIN
// WEB-NBR-SCROLL-01: the neighbour matrix scrolls itself sideways (overflow-x:auto). Safari with classic scroll bars
// shows a bar for an overflow of a pixel or less on a small matrix; scroll only when it overflows by more than 2 px,
// measured by the browser itself, and check again when the window size changes.
function nbrFit(){document.querySelectorAll('#content_inner table[data-xscroll]').forEach(function(t){t.style.overflowX='auto';var r=t.querySelector('tr'),need=t.scrollWidth-t.clientWidth;if(r)need=Math.max(need,r.getBoundingClientRect().width-t.clientWidth);t.style.overflowX=need>2?'auto':'hidden';});}
window.addEventListener('resize',function(){if(cpage=='neighbours')nbrFit();});
// NBR-FIT-JS-END
// SPEC-AUTO-JS-BEGIN
// SPECTRUM-AUTO-01 (operator 2026-12-05): "Scan now" latches. A click starts back-to-back scans without a pause, at
// most SPEC_AUTO_MAX; a second click stops after the scan in flight (one scan blocks the node for about 2 s and cannot
// be cut short). A failed scan or leaving the page stops the series too. State lives here, not on the node: loadPage()
// re-renders the button after every scan, specAfterLoad() restyles it and starts the next scan.
// The next scan starts only from the reload that follows a scan within SPEC_AUTO_RELOAD_MS; a reload that never came
// (reboot, expired login) ends the series instead of resuming it on a later visit of the page.
// entering the page (from another page, or the first load) starts a series by itself;
// specLeave() arms specAuto.entry, the reloads between scans do not.
var SPEC_AUTO_MAX=10,SPEC_AUTO_RELOAD_MS=15000,specAuto={on:false,n:0,busy:false,t:0,entry:true};
function specBtn(){var b=document.getElementById('spec_btn');if(!b)return;b.setAttribute('aria-pressed',specAuto.on?'true':'false');b.textContent=specAuto.on?'Stop ('+specAuto.n+'/'+SPEC_AUTO_MAX+')':'Scan now';b.disabled=specAuto.busy&&!specAuto.on;}
function specRun(){specAuto.busy=true;specAuto.n++;specBtn();fetch('/callfunction/?spectrumscan=').then(function(r){return r.ok;}).catch(function(){return false;}).then(function(ok){specAuto.busy=false;specAuto.t=Date.now();if(!ok||specAuto.n>=SPEC_AUTO_MAX||cpage!='spectrum')specAuto.on=false;specBtn();if(cpage=='spectrum')loadPage('spectrum',csender,false);});}
function specToggle(){if(specAuto.on){specAuto.on=false;specBtn();return;}if(specAuto.busy)return;specAuto.on=true;specAuto.n=0;specRun();}
function specAfterLoad(){var e=specAuto.entry;specAuto.entry=false;if(specAuto.on&&!specAuto.busy&&Date.now()-specAuto.t>SPEC_AUTO_RELOAD_MS)specAuto.on=false;specBtn();if(specAuto.on&&!specAuto.busy)specRun();else if(e&&!specAuto.on&&!specAuto.busy)specToggle();}
function specLeave(){specAuto.on=false;specAuto.entry=true;}
// SPEC-AUTO-JS-END
// TELE-WEB-02: telemetry card of the Settings page. Server markup: #telcard[data-values|parm|unit|ptime], #telpool .telchip[data-kw|label|unit|off],
// #telrows, #telptime, #teloff, #telsave, #telprev, #telstat. telInit() runs from loadPage() after the fragment is in.
// Save = ONE setvalue('telemetry','values|parm|unit|ptime'); the node validates again and the refusal reason is shown by setvalue().
// TELE-JS-BEGIN
var telS=[],telD=null,telDirty=false;
function telQ(i){return document.getElementById(i);}
function telE(s){return String(s).replace(/[&<>"]/g,function(c){return '&#'+c.charCodeAt(0)+';';});}
function telB(s){return encodeURIComponent(s).replace(/%../g,'x').length;}
function telC(k){var c=document.querySelectorAll('#telpool .telchip');for(var i=0;i<c.length;i++)if(c[i].dataset.kw==k)return c[i];return null;}
function telU(k){for(var i=0;i<5;i++)if(telS[i]&&telS[i].k==k)return 1;return 0;}
function telSay(t,e,id){var s=telQ(id||'telstat');s.textContent=t;s.classList.toggle('telerr',!!e);}
function telL(){var n=0,i,s,v=[],p=[],u=[];for(i=0;i<5;i++)if(telS[i])n=i+1;
for(i=0;i<n;i++){s=telS[i];v.push(s?s.k:'');p.push(s?s.l.trim():'');u.push(s?s.u.trim():'');}
return {n:n,v:v.join(','),p:p.join(','),u:u.join(',')};}
function telP(L){var r=[],i,s,t=+telQ('telptime').value;
[['VALUES',L.v],['PARM',L.p],['UNIT',L.u]].forEach(function(x){if(telB(x[1])>49)r.push(x[0]+' is longer than 49 bytes');});
for(i=0;i<5;i++){s=telS[i];if(!s)continue;if(!s.l.trim())r.push('channel '+(i+1)+': label is empty');
if(/[|~{,]/.test(s.l+s.u))r.push('channel '+(i+1)+': no | ~ { or comma in label or unit');}
if(!(t>=5&&t<=120&&t%1==0))r.push('interval must be 5 to 120 minutes');return r;}
function telPrev(){var L=telL(),b=function(l,s){return l+' '+s+'   ('+telB(s)+'/49 bytes)\n';};
telQ('telprev').textContent=L.n?b('--values',L.v)+b('--parm',L.p)+b('--unit',L.u)+'--ptime '+telQ('telptime').value:'--values none\n--parm none\n--unit none\n--ptime '+telQ('telptime').value;}
function telAdd(i,k){var c=telC(k);telS[i]={k:k,l:c?c.dataset.label:'',u:c?c.dataset.unit:''};}
function telFree(k){var i=telS.indexOf(null),n;if(telU(k)){for(n=0;n<5;n++)if(telS[n]&&telS[n].k==k)break;telSay(k+' is already in channel '+(n+1));return;}if(i<0||i>4){telSay('All 5 channels are in use; remove one first.',1);return;}telAdd(i,k);telR();}
function telR(){var h='',i,s,c=document.querySelectorAll('#telpool .telchip');
for(i=0;i<5;i++){s=telS[i];var n=i+1;
h+='<div class="telrow" data-i="'+i+'"'+(s?' draggable="true"':'')+'><b>'+n+'</b> ';
if(!s)h+='<span>empty (tap a value above)</span>';
else h+='<span>'+telE(s.k)+(s.x?' (unsupported)':'')+'</span> <input data-f="l" maxlength="7" aria-label="Channel '+n+' label (PARM)" value="'+telE(s.l)+'"> <input data-f="u" maxlength="7" aria-label="Channel '+n+' unit (UNIT)" value="'+telE(s.u)+'">'
+' <button type="button" data-a="up" aria-label="Move channel '+n+' up"'+(i?'':' disabled')+'>&#8593;</button><button type="button" data-a="down" aria-label="Move channel '+n+' down"'+(i<4?'':' disabled')+'>&#8595;</button><button type="button" data-a="rm" aria-label="Remove '+telE(s.k)+' from channel '+n+'">&#10005;</button>';
h+='</div>';}
telQ('telrows').innerHTML=h;telDirty=true;
for(i=0;i<c.length;i++){var u=telU(c[i].dataset.kw);c[i].draggable=!u;c[i].classList.toggle('teldis',!!u);c[i].setAttribute('aria-disabled',u?'true':'false');}
telPrev();telSay('');document.dispatchEvent(new Event('telchange'));}
function telAct(i,a){var j=a=='up'?i-1:a=='down'?i+1:i,t;if(j<0||j>4)return;if(a=='rm')telS[i]=null;else{t=telS[i];telS[i]=telS[j];telS[j]=t;}
telR();var r=telQ('telrows').querySelector('[data-i="'+j+'"]'),b=r&&(r.querySelector('[data-a="'+a+'"]:not([disabled])')||r.querySelector('button:not([disabled])'))||document.querySelector('#telpool .telchip:not(.teldis)');if(b)b.focus();}
function telDrop(i){var d=telD,t;telD=null;if(!d)return;if(d.k){if(telU(d.k))return;telAdd(i,d.k);}else{t=telS[i];telS[i]=telS[d.i];telS[d.i]=t;}telR();}
function telSave(){var L=telL(),p=telP(L);if(p.length){telSay('Not set: '+p.join('; ')+'.',1);return;}
telSay('Sending ...');telDirty=false;setvalue('telemetry',(L.n?L.v+'|'+L.p+'|'+L.u:'none|none|none')+'|'+telQ('telptime').value,true);}
function telInit(){if(typeof sympDraw=='function')sympDraw();var c=telQ('telcard'),d,v,pl,ul,i,k,x,ch=document.querySelectorAll('#telpool .telchip');if(typeof posbInit=='function')posbInit();if(!c||c.dataset.ti)return;c.dataset.ti=1;d=c.dataset;telS=[null,null,null,null,null];
v=(d.values||'').trim();pl=d.parm&&d.parm!='none'?d.parm.split(','):[];ul=d.unit&&d.unit!='none'?d.unit.split(','):[];
if(v&&v!='none'&&v.indexOf('T:')!=0){v=v.split(',');for(i=0;i<5&&i<v.length;i++){k=v[i].trim();if(!k)continue;x=telC(k);
telS[i]={k:k,x:!x,l:pl[i]!==undefined?pl[i].trim():x?x.dataset.label:'',u:ul[i]!==undefined?ul[i].trim():x?x.dataset.unit:''};}}
var tp=telQ('telptime');tp.value=d.ptime||15;tp.defaultValue=tp.value;
for(i=0;i<ch.length;i++)(function(e){var k=e.dataset.kw;e.textContent=k+' '+e.dataset.unit+(e.dataset.off?' (sensor off)':'');e.tabIndex=0;e.setAttribute('role','button');e.setAttribute('aria-label',k+', '+e.dataset.unit+(e.dataset.off?', sensor off':'')+', press Enter to add');
e.addEventListener('dragstart',function(ev){telD={k:k};if(ev.dataTransfer)ev.dataTransfer.setData('text/plain',k);});
e.addEventListener('keydown',function(ev){if(ev.key=='Enter'||ev.key==' '){ev.preventDefault();telFree(k);}});
e.addEventListener('click',function(){telFree(k);});})(ch[i]);
var po=telQ('telpool'),ro=telQ('telrows');
po.addEventListener('dragover',function(ev){if(telD&&telD.i!==undefined)ev.preventDefault();});
po.addEventListener('drop',function(ev){ev.preventDefault();if(telD&&telD.i!==undefined){telS[telD.i]=null;telD=null;telR();}});
ro.addEventListener('dragover',function(ev){ev.preventDefault();});
ro.addEventListener('dragstart',function(ev){var r=ev.target.closest&&ev.target.closest('.telrow');if(ev.target.tagName=='INPUT'){ev.preventDefault();return;}if(r&&telS[+r.dataset.i]){telD={i:+r.dataset.i};if(ev.dataTransfer)ev.dataTransfer.setData('text/plain',telS[telD.i].k);}});
ro.addEventListener('drop',function(ev){var r=ev.target.closest&&ev.target.closest('.telrow');ev.preventDefault();if(r)telDrop(+r.dataset.i);});
ro.addEventListener('click',function(ev){var b=ev.target.closest&&ev.target.closest('button'),r=b&&b.closest('.telrow');if(r)telAct(+r.dataset.i,b.dataset.a);});
ro.addEventListener('input',function(ev){var t=ev.target,r=t.closest('.telrow');if(r&&t.dataset.f){telS[+r.dataset.i][t.dataset.f]=t.value;telDirty=true;telPrev();}});
telQ('telptime').addEventListener('input',function(){telDirty=true;telPrev();});
telQ('teloff').addEventListener('click',function(){telS=[null,null,null,null,null];telR();telSay('Channels cleared; press the check mark to switch telemetry off.');});
telQ('telsave').addEventListener('click',telSave);
telR();telDirty=false;}
// TELE-JS-END
// POSFRAME-BUILDER 3b: position frame builder ("Position frame and Sensor Data" card, same page as the Telemetry card). Server markup:
// #poscard[data-posvals|inuse|tswap|postime|budget|atxt|name|grc|left|b|bsrc|a|asrc|n|nsrc|r|pos|possrc], #pospool .telchip[data-kw|unit|now|max|src|off],
// #posrows, #posptime, #posreset, #possave, #posprev, #posstat; comment and name come live from #pfcomment / #pfname.
// Save = ONE setvalue('posframe','KEYWORDS|TSWAP|POSTIME'); the node validates again. posbInit() runs from telInit() (loadPage), telchange re-renders.
// POSB-JS-BEGIN
var posbLs=0,posS=[],posSw=0,posS0=[],posSw0=0,posT0='',posL=[],posD=null,posOver=0,posDirty=false,posWhy='',posPv=null;
function posbC(k){return document.querySelector('#pospool .telchip[data-kw="'+k+'"]');}
function posbIn(k){for(var i=0;i<telS.length;i++)if(telS[i]&&telS[i].k==k)return 1;return 0;}
function posbTag(k,t,sw){return t&&(k=='temp'||k=='onewire')?t.replace(/^\/[TO]=/,'/'+((k=='temp')==!sw?'T':'O')+'='):t;}
function posbBytes(t,x){return t.length==x?t.length+' B':t.length+'&ndash;'+x+' B';}
// comment and name as the node counts them (posBudgetInputs): bytes, comment cut at 25, "none" and empty are nothing, the name counts its '#'
function posbCm(v){v=v.trim();return v=='none'?0:Math.min(telB(v),25);}
function posbNm(v){v=v.trim();return v&&v!='none'?telB(v)+1:0;}
function posbCut(v,n){while(v.length&&telB(v)>n)v=v.slice(0,-1);return v;}
// a field counts its live value only after an edit: unedited it is the saved value, which the node counted (data-atxt / data-name).
// The unedited value is the one the page was built with (data-pb0), not defaultValue, which setvalue() moves on a save without a reload.
function posbTxt(d){var c=telQ('pfcomment'),n=telQ('pfname'),ce=c&&c.value!==(c.dataset.pb0!==undefined?c.dataset.pb0:c.defaultValue),ne=n&&n.value!==(n.dataset.pb0!==undefined?n.dataset.pb0:n.defaultValue);
return {cm:ce?posbCm(c.value):(+d.atxt||0),nm:ne?posbNm(n.value):(+d.name||0),ce:ce,ne:ne,cu:!!(c&&c.value!==c.defaultValue)||!!(n&&n.value!==n.defaultValue)};}
// The byte math of the builder, no DOM: d = the data-* of #poscard (inuse, budget, b, a, n, grc = bytes of the groups tag, also without a position), S = selected keywords, cf(k) = {now,max} of the chip or null,
// cm / nm = comment and name bytes (name with its '#'), tel = a telemetry row is set, sw = temperatures swapped. Counts the way posBudgetCheck() does:
// text + /B /A /N at their longest + the groups tag + every selected value at its longest; over > 0 = the node refuses. A classic frame with telemetry on
// holds its values back now (held), but the builder frame sent after the save carries them, so they count.
// POS-VKEY-01: the first selected U/I/G/C value (vbus, vcurrent, gasres, co2) also adds the 4 B key /V=n (after the groups tag) that sets the telemetry layout on APRS-IS;
// max counts it once by selection (as posBudgetCheck), now and key only from values with a reading (as posBuilderAssemble). key: U or I -> /V=5, else C -> /V=2, else G -> /V=3, else ''.
function posbModel(d,S,cf,cm,nm,tel,sw){var bud=+d.budget||100,txt=cm+nm,grc=+d.grc||0,now=txt+grc,max=txt+grc,rows=[],first=-1,kd=0,ks=[],i,k,c,nw,mx,ov;
[['b',6],['a',9],['n',4]].forEach(function(x){now+=(d[x[0]]||'').length;max+=x[1];});
for(i=0;i<S.length;i++){k=S[i];c=cf(k);if(!c){rows.push({k:k,i:i,unk:1});continue;}
nw=posbTag(k,c.now||'',sw);mx=posbTag(k,c.max||'',sw);now+=nw.length;max+=mx.length;if(/^(vbus|vcurrent|gasres|co2)$/.test(k)){if(!kd){kd=1;max+=4;}if(nw)ks.push(k);}ov=max>bud;if(ov&&first<0)first=i;
rows.push({k:k,i:i,nw:nw,mx:mx,over:ov,held:d.inuse!='1'&&tel?1:0,c:c});}
now+=ks.length?4:0;
return {bud:bud,txt:txt,grc:grc,now:now,max:max,over:max-bud,first:first,rows:rows,key:posbKey(ks)};}
function posbKey(S){function h(k){return S.indexOf(k)>=0;}return h('vbus')||h('vcurrent')?'/V=5':h('co2')?'/V=2':h('gasres')?'/V=3':'';}
// the frame the beacon would carry after the save: position head, comment, #name, /B /A /N, the values that have a reading, groups
function posbFrame(d,m,c,n,tx){var f=d.pos||'',cv=c?c.value.trim():'',nv=n?n.value.trim():'',i;if(!f)return '';
if(cv&&cv!='none')f+=tx.ce?posbCut(cv,25):cv;if(nv&&nv!='none')f+='#'+nv;
f+=(d.b||'')+(d.a||'')+(d.n||'');for(i=0;i<m.rows.length;i++)if(!m.rows[i].unk)f+=m.rows[i].nw;return f+(d.r||'')+(m.key||'');}
function posbPrev(d,m,tx){var pre=telQ('pfpre'),cap=telQ('pfcap'),by=telQ('pfbytes'),show,f,len;if(!pre)return;
if(!posPv)posPv={pre:pre.textContent,cap:cap?cap.textContent:'',by:by?by.textContent:''};
show=(posDirty||tx.ce||tx.ne)&&d.pos;
if(show){f=posbFrame(d,m,telQ('pfcomment'),telQ('pfname'),tx);len=telB(f);pre.textContent=f;
if(cap)cap.textContent=(posDirty||tx.cu?'Preview with your unsaved changes':'Preview with your saved changes')+((d.inuse!='1'&&!(d.b||d.a||d.n)&&m.rows.length)?' (battery, altitude and neighbours are added once this frame is saved)':'');
if(by)by.textContent='payload '+len+' bytes';
if(typeof posFrameInit=='function')posFrameInit(len,+telQ('posptime').value);}
else{pre.textContent=posPv.pre;if(cap)cap.textContent=posPv.cap;if(by)by.textContent=posPv.by;if(typeof posFrameInit=='function')posFrameInit();}}
function posbR(){var ps,q=telQ('poscard'),d,h,n=0,i,k,c,t,tx,m,r,x,b,rows='',tel=0,over,cp,sv,ch,u,a,cv,nv,src;if(!q||!telQ('posrows'))return;d=q.dataset;
tx=posbTxt(d);for(i=0;i<telS.length;i++)if(telS[i])tel=1;
m=posbModel(d,posS,function(kk){var e=posbC(kk);return e?e.dataset:null;},tx.cm,tx.nm,tel,posSw);
function row(kk,air,s,by,right,cls){n++;return '<div class="telrow'+(cls?' '+cls:'')+'"><b>'+n+'</b><span class="pfk">'+telE(kk)+'</span><span class="pfair">'+air+'</span><span class="pfsrc">'+s+'</span><span class="pfb">'+by+'</span>'+right+'</div>';}
function na(){return '<span class="pfm pfna">not available</span>';}
var MAND='<span class="pfm">mandatory</span>',OPTL='<span class="pfm">optional</span>';
cv=(telQ('pfcomment')||{value:''}).value.trim();nv=(telQ('pfname')||{value:''}).value.trim();
h='<div class="telrow pfhd" aria-hidden="true"><span>#</span><span>Value</span><span>Sent as (now / longest)</span><span>Source</span><span>Bytes</span><span></span></div>';
ps=d.pos||'';h+=row('position',ps.length>=19?telE(ps.slice(0,-1))+'<br><span class="pfmax">then symbol '+telE(ps.slice(-1))+' (not a separator)</span>':telE(ps),telE(d.possrc||''),ps.length+' B',MAND);
h+=tx.cm?row('comment',telE(cv),'field APRS Comment above',tx.cm+' B',OPTL):row('comment','&ndash;','not sent: field APRS Comment above is empty','0 B',OPTL,'pfoff');
h+=tx.nm?row('name','#'+telE(nv),'field Operator Name above',tx.nm+' B',OPTL):row('name','&ndash;','not sent: field Operator Name above is empty','0 B',OPTL,'pfoff');
[['batt',d.b,6,d.bsrc,posbIn('batt')||posbIn('proz')],['alt',d.a,9,d.asrc,0],['neighbours',d.n,4,d.nsrc,0]].forEach(function(z){var w=z[1]||'';
h+=row(z[0],w?telE(w)+'<br><span class="pfmax">up to '+z[2]+' B</span>':na(),telE(z[3]||'')+(z[4]?'<br><span class="pfalso">also in telemetry</span>':''),posbBytes(w,z[2]),MAND,w?'':'pfoff');});
for(i=0;i<m.rows.length;i++){r=m.rows[i];k=r.k;
if(r.unk){rows+=row(k,'&ndash;','unknown value','0 B','<span class="pfbtn"><button type="button" data-i="'+i+'" data-a="rm" aria-label="Remove '+telE(k)+' from the frame">&#10005;</button></span>','pfoff');continue;}
x=r.c;
b='<span class="pfbtn"><button type="button" data-i="'+i+'" data-a="up" aria-label="Move '+telE(k)+' up"'+(i?'':' disabled')+'>&#8593;</button><button type="button" data-i="'+i+'" data-a="down" aria-label="Move '+telE(k)+' down"'+(i<posS.length-1?'':' disabled')+'>&#8595;</button><button type="button" data-i="'+i+'" data-a="rm" aria-label="Remove '+telE(k)+' from the frame">&#10005;</button></span>';
t=r.nw?(r.mx&&r.mx!=r.nw?telE(r.nw)+'<br><span class="pfmax">up to '+telE(r.mx)+'</span>':telE(r.nw)):na();
if(k=='temp'||k=='onewire'){var isT=r.nw?r.nw.charAt(1)=='T':((k=='temp')==!posSw);t='<select data-k="'+k+'" aria-label="'+k+' is sent as"><option value="T"'+(isT?' selected':'')+'>/T= indoor</option><option value="O"'+(isT?'':' selected')+'>/O= outdoor</option></select><br>'+t;}
src=r.held?'not sent now: telemetry is on (sent once you save this frame)':telE(x.src||'')+(x.off?' (no reading now)':'');
rows+=row(k,t,src+(posbIn(k)?'<br><span class="pfalso">also in telemetry</span>':'')+(posL.indexOf(k)>=0?'<br><span class="pfovt">left out of the last frame</span>':'')+(r.over?'<br><span class="pfovt">over budget</span>':''),posbBytes(r.nw,r.mx.length),b,r.over?'pfover':(r.held?'pfoff':''));}
h+=rows;h+=row('groups',d.r?telE(d.r):(m.grc?'/R=... (not shown without a position)':'&ndash;'),'Groups card on page Messages',m.grc+' B',MAND);
if(m.key)h+=row('APRS-IS key',telE(m.key),'sets the telemetry layout on APRS-IS','4 B',MAND);
over=m.over;posOver=over;
h+='<div class="telrow pfsum'+(over>0?' pfbad':'')+'"><b></b><span class="pfk">Total</span><span class="pfair">text '+m.txt+' B + tags '+(m.now-m.txt)+' B now, up to '+(m.max-m.txt)+' B</span><span class="pfsrc">'+(over>0?'over budget by '+over+' B':(m.bud-m.max)+' B left')+'</span><span class="pfb">'+m.max+'/'+m.bud+'</span><span class="pfm'+(over>0?' pfmbad':'')+'">'+(over>0?'too long':'fits')+'</span></div>';
telQ('posrows').innerHTML=h;
ch=document.querySelectorAll('#pospool .telchip');for(i=0;i<ch.length;i++){k=ch[i].dataset.kw;u=posS.indexOf(k)>=0;a=posbIn(k);ch[i].draggable=!u;ch[i].classList.toggle('teldis',u);ch[i].setAttribute('aria-disabled',u?'true':'false');
ch[i].textContent=k+' '+ch[i].dataset.unit+(ch[i].dataset.off?' (no reading now)':'')+(a?' (also in telemetry)':'');
ch[i].setAttribute('aria-label',k+', '+ch[i].dataset.unit+(ch[i].dataset.off?', no reading now':'')+(a?', also in telemetry':'')+(u?', already in the frame':', press Enter to add'));}
cp=telQ('posclassic');if(cp)cp.textContent=d.inuse!='1'?'Classic frame: save this frame to choose its values yourself.':'';
telQ('posprev').textContent='--posvalues '+(posS.length?posS.join(','):'none')+'   (up to '+m.max+'/'+m.bud+' bytes)\n--tempswap '+(posSw?'on':'off')+'\n--postime '+telQ('posptime').value;
sv=telQ('possave');sv.setAttribute('aria-disabled',over>0?'true':'false');sv.title=over>0?'Over budget: remove values to save':'';
telSay(over>0?'Over budget by '+over+' bytes: comment, name and tags need up to '+m.max+' of '+m.bud+' bytes with the longest possible values. Shorten the comment or name, or remove a value, to save.':posWhy,over>0||!!posWhy,'posstat');
posbPrev(d,m,tx);}
function posbAdd(k){if(posS.indexOf(k)>=0)return;posS.push(k);posWhy='';posDirty=true;posbR();}
function posbAct(i,a){var j=a=='up'?i-1:i+1,t,r,f;if(a=='rm')posS.splice(i,1);else{if(j<0||j>=posS.length)return;t=posS[i];posS[i]=posS[j];posS[j]=t;}posWhy='';posDirty=true;posbR();
r=telQ('posrows').querySelector('button[data-i="'+(a=='rm'?Math.min(i,posS.length-1):j)+'"][data-a="'+a+'"]:not([disabled])');f=r||telQ('posrows').querySelector('button:not([disabled])')||document.querySelector('#pospool .telchip:not(.teldis)');if(f)f.focus();}
// A refusal of the node (setvalue() alerts it and reloads the page) is also written to #posstat after the reload; comment and name count with their saved value there.
function posbSave(){var c=telQ('pfcomment'),n=telQ('pfname'),ed=(c&&c.value!==c.defaultValue)||(n&&n.value!==n.defaultValue);
posWhy='';if(posOver>0){telSay('Not saved: over budget by '+posOver+' bytes. Remove a value first.',1,'posstat');return;}
telSay('Sending ...'+(ed?' Comment and name count with their saved value; save them first.':''),0,'posstat');posDirty=false;
setvalue('posframe',(posS.length?posS.join(','):'none')+'|'+posSw+'|'+telQ('posptime').value,true,function(j){if(j['returncode']!=0)posWhy='Not saved by the node: '+(j['why']||'refused')+'. Save comment and name first; they count with their saved value.';});}
function posbSet(v,sw,t){var p=telQ('posptime'),i,f=0;posS=v.slice();posSw=sw;for(i=0;i<p.options.length;i++)if(p.options[i].value==t)f=1;
if(!f&&t){var o=document.createElement('option');o.value=t;o.textContent='custom ('+Math.round(t/60)+' min)';p.appendChild(o);}if(t)p.value=t;}
function posbInit(){var c=telQ('poscard'),d,v,ch,i,p;if(!c||c.dataset.pi||!telQ('posrows'))return;c.dataset.pi=1;d=c.dataset;posPv=null;
['pfcomment','pfname'].forEach(function(id){var e=telQ(id);if(e)e.dataset.pb0=e.defaultValue;});
v=(d.posvals||'').trim();v=v&&v!='none'?v.split(',').map(function(x){return x.trim();}).filter(function(x){return x;}):[];
posL=(d.left||'').split(',').map(function(x){return x.trim();}).filter(function(x){return x;});
posbSet(v,d.tswap=='1'?1:0,d.postime);posS0=posS.slice();posSw0=posSw;posT0=telQ('posptime').value;
if(!telQ('posclassic')){p=document.createElement('p');p.id='posclassic';p.className='hint';p.setAttribute('role','status');telQ('posrows').parentNode.insertBefore(p,telQ('posrows'));}
ch=document.querySelectorAll('#pospool .telchip');
for(i=0;i<ch.length;i++)(function(e){var k=e.dataset.kw;e.tabIndex=0;e.setAttribute('role','button');
e.addEventListener('dragstart',function(ev){posD={k:k};if(ev.dataTransfer)ev.dataTransfer.setData('text/plain',k);});
e.addEventListener('keydown',function(ev){if(ev.key=='Enter'||ev.key==' '){ev.preventDefault();if(!e.classList.contains('teldis'))posbAdd(k);}});
e.addEventListener('click',function(){if(!e.classList.contains('teldis'))posbAdd(k);});})(ch[i]);
var ro=telQ('posrows');
ro.addEventListener('dragover',function(ev){ev.preventDefault();});
ro.addEventListener('drop',function(ev){ev.preventDefault();if(posD&&posD.k)posbAdd(posD.k);posD=null;});
ro.addEventListener('click',function(ev){var b=ev.target.closest&&ev.target.closest('button');if(b&&b.dataset.a)posbAct(+b.dataset.i,b.dataset.a);});
ro.addEventListener('change',function(ev){var s=ev.target;if(s.tagName=='SELECT'&&s.dataset.k){var wantT=s.value=='T';posSw=(s.dataset.k=='temp')?(wantT?0:1):(wantT?1:0);posWhy='';posDirty=true;posbR();}});
telQ('posptime').addEventListener('change',function(){posWhy='';posDirty=true;posbR();});
['pfcomment','pfname'].forEach(function(id){var e=telQ(id);if(e)e.addEventListener('input',function(){posWhy='';posbR();});});
telQ('posreset').addEventListener('click',function(){posbSet(posS0,posSw0,posT0);posWhy='';posDirty=false;posbR();});
telQ('possave').addEventListener('click',posbSave);
if(!posbLs){posbLs=1;document.addEventListener('telchange',posbR);}
posDirty=false;posbR();}
// POSB-JS-END
// APRSWX-WEB: configurator + preview of the card "Weather to APRS-IS over Wi-Fi" (WX page, ESP32). Server markup: #awxcard[data-fields = stored list],
// #awxpool .telchip[data-kw|label|off], #awxrows, #awxsave, #awxcmd, #awxstat, #awxline, #awxtext, #awxlast; outside #awxcard: #awx_missing, #awx_sendst.
// The list comes from data-fields (never from defaults); without one the preview seeds it, and until then #awxsave is disabled.
// Words of --aprswxfields: wind,gust,t:main,t:second,hum,b:qnh,b:station. Save = ONE setvalue('aprswxfields',list,false) (the node refuses with
// a reason, setvalue() shows it; the status line follows the preview after the save). The preview is fetched when the card is open (init or toggle). GET /aprswxpreview (JSON on,fields,line,text,missing,last{t,result}); textContent only.
// APRSWX-JS-BEGIN
var awxS={wind:'',gust:'',temp:'',hum:'',press:''},awxD=null,awxK=0,awxDirty=false;   // awxK: the stored field list is known (data-fields or a preview), else the save stays off
var AWX_ROWS=[['wdir','Wind direction',0],['wind','Wind',['wind']],['gust','Gust',['gust']],['temp','Temperature',['t:main','t:second']],['rain','Rain',0],['hum','Humidity',['hum']],['press','Pressure',['b:qnh','b:station']],['lum','Luminosity',0]];
var AWX_LBL={'wind':'wind','gust':'gust','t:main':'temp main','t:second':'temp second','hum':'hum','b:qnh':'press QNH','b:station':'press station'};
function awxQ(i){return document.getElementById(i);}
function awxRow(k){for(var i=0;i<AWX_ROWS.length;i++){if(AWX_ROWS[i][2]&&AWX_ROWS[i][2].indexOf(k)>=0)return AWX_ROWS[i][0];}return '';}
function awxSay(t,e){var s=awxQ('awxstat');if(!s)return;s.textContent=t;s.classList.toggle('telerr',!!e);}
function awxList(){var r=[],i,v;['wind','gust','temp','hum','press'].forEach(function(k){v=awxS[k];if(v)r.push(v);});return r;}
function awxSet(l){var i,k,r;awxS={wind:'',gust:'',temp:'',hum:'',press:''};l=String(l||'').split(',');for(i=0;i<l.length;i++){k=l[i].trim();r=awxRow(k);if(r&&!(r=='gust'&&!awxS.wind))awxS[r]=k;}if(!awxS.wind)awxS.gust='';}
function awxHave(r){var i;if(!r[2])return 0;for(i=0;i<r[2].length;i++)if(document.querySelector('#awxpool .telchip[data-kw="'+r[2][i]+'"]'))return 1;return 0;}
function awxR(){var h='',i,r,v,c=document.querySelectorAll('#awxpool .telchip'),sel=awxList();
for(i=0;i<AWX_ROWS.length;i++){r=AWX_ROWS[i];v=awxS[r[0]];
h+='<div class="telrow" data-r="'+r[0]+'"><b>'+r[1]+'</b> ';
if(!v&&!awxHave(r))h+='<span class="awxgrey" style="color:var(--mcmute)">no sensor</span>';
else if(!v)h+='<span>empty (tap a value above)</span>';
else h+='<span>'+AWX_LBL[v]+'</span> <button type="button" data-a="rm" aria-label="Remove '+AWX_LBL[v]+' from '+r[1]+'">&#10005;</button>';
h+='</div>';}
awxQ('awxrows').innerHTML=h;
for(i=0;i<c.length;i++){v=sel.indexOf(c[i].dataset.kw)>=0;c[i].classList.toggle('teldis',v);c[i].setAttribute('aria-pressed',v?'true':'false');}
awxQ('awxcmd').textContent='--aprswxfields '+sel.join(',');awxQ('awxsave').disabled=!awxK;}
function awxPlace(k){var r=awxRow(k);if(!r)return;if(r=='gust'&&!awxS.wind){awxSay('gust needs wind; place wind first.',1);return;}awxS[r]=k;awxDirty=true;awxR();awxSay('');}
function awxRm(r){awxS[r]='';awxDirty=true;if(r=='wind')awxS.gust='';awxR();awxSay('');}
function awxFocus(){var b=document.querySelector('#awxpool .telchip:not(.teldis)')||awxQ('awxsave');if(b&&b.focus)b.focus();}
function awxDrop(r){var d=awxD;awxD=null;if(!d)return;if(awxRow(d)!=r){awxSay(AWX_LBL[d]+' does not fit this row.',1);return;}awxPlace(d);}
function awxSave(){var l=awxList(),v;if(!awxK)return;if(!awxS.temp&&!awxS.hum&&!awxS.press){awxSay('Choose at least one of temperature, humidity, pressure.',1);return;}
v=l.join(',');awxSay('Sending ...');awxDirty=false;setvalue('aprswxfields',v,false);setTimeout(function(){awxPrev(v);},600);}
function awxNone(){var m=awxQ('awx_missing');awxQ('awxline').textContent='Preview not available.';awxQ('awxtext').textContent='';awxQ('awxlast').textContent='';if(m){m.textContent='';m.hidden=true;}}
function awxNorm(l){return String(l||'').split(',').map(function(x){return x.trim();}).join(',');}
function awxShow(j,sent){var l=awxQ('awxline'),m=awxQ('awx_missing'),la=j.last,f=typeof j.fields=='string'?j.fields:'';if(!awxK&&f){if(!awxDirty)awxSet(f);awxK=1;awxR();}
if(j.line){l.textContent=String(j.line);awxQ('awxtext').textContent=String(j.text||'');}else{l.textContent=String(j.text||'No report possible.');awxQ('awxtext').textContent='';}
awxQ('awxlast').textContent=la&&la.t?'Last attempt: '+la.t+' '+(la.result||''):'Last attempt: none';
// reports off: a missing setting is no warning (turning the switch on refuses with the reason)
if(m){var ms=j.on&&j.missing;m.textContent=ms?'Not sent: '+j.missing:'';m.hidden=!ms;}
if(sent!==undefined)awxSay(awxNorm(f)==sent?'Saved.':'Sent; the node has not confirmed the new list yet.');}
function awxPrev(sent){if(!awxQ('awxcard'))return;fetch('/aprswxpreview').then(function(r){return r.json();}).then(function(j){if(!j||typeof j!='object')throw 0;if(awxQ('awxcard'))awxShow(j,sent);}).catch(function(){if(!awxQ('awxcard'))return;awxNone();if(sent!==undefined)awxSay('Sent; preview not available.');});}
function awxPrevSoon(){setTimeout(function(){awxPrev();},1500);}
// "Send weather report now": the node answers {"sendaprswx":"ok"} or, refusing, 422 {"sendaprswx":"failed","why":"..."}; the reason lands in #awx_sendst.
function awxSendNow(){var s=awxQ('awx_sendst');if(s)s.textContent='';fetch('/callfunction/?sendaprswx=').then(function(r){return r.json();}).then(function(j){if(s)s.textContent=j&&j.sendaprswx=='failed'?(j.why?'Not sent: '+j.why:'The weather report could not be started.'):'';},function(){if(s)s.textContent='No answer from the node.';}).then(awxPrevSoon);}
function awxInit(){var c=awxQ('awxcard'),ch=document.querySelectorAll('#awxpool .telchip'),i,t,ro;if(!c||c.dataset.ai)return;c.dataset.ai=1;awxDirty=false;awxSet(c.dataset.fields);awxK=awxList().length?1:0;
for(i=0;i<ch.length;i++)(function(e){var k=e.dataset.kw;e.textContent=AWX_LBL[k]+(e.dataset.off?' (sensor off)':'');e.tabIndex=0;e.setAttribute('role','button');e.setAttribute('aria-label',AWX_LBL[k]+(e.dataset.off?', sensor off':'')+', press Enter to place');
e.draggable=true;e.addEventListener('dragstart',function(ev){awxD=k;if(ev.dataTransfer)ev.dataTransfer.setData('text/plain',k);});
e.addEventListener('keydown',function(ev){if(ev.key=='Enter'||ev.key==' '){ev.preventDefault();awxPlace(k);}});
e.addEventListener('click',function(){awxPlace(k);});})(ch[i]);
ro=awxQ('awxrows');
ro.addEventListener('dragover',function(ev){ev.preventDefault();});
ro.addEventListener('drop',function(ev){var r=ev.target.closest&&ev.target.closest('.telrow');ev.preventDefault();if(r)awxDrop(r.dataset.r);});
ro.addEventListener('click',function(ev){var b=ev.target.closest&&ev.target.closest('button'),r=b&&b.closest('.telrow');if(r){awxRm(r.dataset.r);awxFocus();}});
awxQ('awxsave').addEventListener('click',awxSave);
t=c.closest&&c.closest('.collapsablecard');t=t&&t.querySelector('.cardtoggle');if(t)t.addEventListener('click',function(){awxPrev();});
var sw=awxQ('aprswx');if(sw)sw.addEventListener('change',awxPrevSoon);
awxR();if(c.closest&&c.closest('.cardopen'))awxPrev();}
// APRSWX-JS-END
// POS-CFG-01 w5: air time of the "Position frame" card (Semtech SX127x datasheet 4.1.1.7, explicit header, CRC on).
// Server markup: #pfcard[data-sf|bw (Hz)|cr (4/x: 5..8)|pre|ovh (header + trailer bytes)|plen (payload bytes)|int (s)], #pfair.
// posFrameInit() runs from mcCardsApply(), i.e. after every page load and autorefresh. posFrameInit(plen,interval) is the same line for the
// frame the builder shows with unsaved changes (POSB-JS posbPrev) and the interval selected there.
// POSFRAME-JS-BEGIN
function posToA(sf,bw,cr,pre,len){var ts=Math.pow(2,sf)/bw,de=ts>=0.016?1:0,n=8*len-4*sf+28+16,s=8+Math.max(Math.ceil(n/(4*(sf-2*de)))*cr,0);return(pre+4.25)*ts+s*ts;}
function posFrameInit(pl,iv){var c=document.getElementById('pfcard'),o=document.getElementById('pfair'),d,p,f,t,i,h,k;if(!c||!o)return;d=c.dataset;p=pl!==undefined?pl:+d.plen;if(!(p>0)){o.textContent='';return;}f=p+(+d.ovh);t=posToA(+d.sf,+d.bw,+d.cr,+d.pre,f);i=iv!==undefined?iv:+d.int;k=1+Math.max(+d.hops||0,0);h=i>0?Math.round(t*3600/i*k):0;o.textContent='Frame on air '+f+' bytes (payload '+p+' + header and trailer '+(+d.ovh)+'). Airtime '+t.toFixed(2)+' s per send'+(i>0?', at least '+h+' s per hour at the set interval of '+i+' s ('+(k-1)+(k==2?' hop':' hops')+': up to '+k+' transmission'+(k==1?'':'s')+', relayed copies carry a longer path)':'')+'.';}
// POSFRAME-JS-END
// VIAWARN-JS-BEGIN
// Station card: turning Via on asks first. The switch stays off until "Turn Via on anyway"; Cancel,
// Escape and the backdrop leave it off and save nothing. Switching off saves at once.
function viaWarn(sw){var back;if(!sw.checked){setvalue('via','off',false);return;}sw.checked=false;if(typeof viaSync=='function')viaSync();
back=function(){if(typeof viaSync=='function')viaSync();if(sw.focus)sw.focus();};
mcDlg('Turn on Via?','Not recommended. Do not turn this on unless you fully understand the consequences: a via path causes packet loss and makes your own transmissions less reliable.',
[['Cancel','',back],['Turn Via on anyway','dlgdanger',function(){sw.checked=true;setvalue('via','on',false);back();}]],1);}
// VIAWARN-JS-END
// SYMPICK-JS-BEGIN
// Position page: APRS symbol picker, all boards (about 8 KB of flash). Markup: button#symbtn[data-t table,
// data-c code, data-s URL of aprs-sym-top.png]. The sprite holds only the 32 most-used symbols (SYMTOP, mcsym.js, MeshMap census),
// 8 tiles of 24 px per row; every symbol has its name (SYMN0 / table, SYMN1 \ table and overlays, index = code - 33). An overlay
// (table 0-9 A-Z) is the alternate tile with the overlay character on top. Tabs: Most used (tiles), Primary, Alternate, Overlay
// (named lists); a search box filters both tables by name. A pick saves symid, then symcd. Tiles and rows are native buttons.
var sympB=null,sympTb='top',sympO='A',sympD=null,sympBody=null,sympQ='';
function sympEl(tag,cls,txt){var e=document.createElement(tag);if(cls)e.className=cls;if(txt!==undefined)e.textContent=txt;return e;}
function sympIdx(t,c){var b=t=='/'?'/':'\\',s=typeof SYMTOP=='string'?SYMTOP:'',i;for(i=0;i+1<s.length;i+=2)if(s.charAt(i)==b&&s.charAt(i+1)==c)return i/2;return -1;}
function sympName(t,c){var n=t=='/'?(typeof SYMN0!='undefined'?SYMN0:null):(typeof SYMN1!='undefined'?SYMN1:null),i=c.charCodeAt(0)-33;return n&&n[i]?n[i]:'';}
function sympLabel(t,c){var n=sympName(t,c);return(n?n+', ':'')+'table '+t+' symbol '+c;}
function sympTile(t,c){var i=sympIdx(t,c),b=sympB||document.getElementById('symbtn'),e;if(i<0||!b)return null;e=sympEl('span','symtile');e.style.backgroundImage='url('+b.dataset.s+')';e.style.backgroundPosition=(-(i%8)*24)+'px '+(-Math.floor(i/8)*24)+'px';if(t!='/'&&t!='\\')e.appendChild(sympEl('span','symov',t));return e;}
function sympDraw(){var b=document.getElementById('symbtn'),t,c,i,n;if(!b)return;sympB=b;t=b.dataset.t;c=b.dataset.c;b.textContent='';i=sympTile(t,c);if(i)b.appendChild(i);b.appendChild(sympEl('span','symcode',t+c));n=sympName(t,c);if(n)b.appendChild(sympEl('span','symname',n));b.setAttribute('aria-label','APRS symbol: '+sympLabel(t,c)+'. Change symbol');}
function sympTab(n){sympTb=n;sympQ='';sympRender(1);}
function sympOv(ch){var f;sympO=ch;sympRender(0);f=sympBody&&sympBody.querySelector?sympBody.querySelector('.symovb[data-ov="'+ch+'"]'):null;if(!f&&sympBody)f=(function q(e){var i,r;if(e.dataset&&e.dataset.ov==ch)return e;for(i=0;e.children&&i<e.children.length;i++){r=q(e.children[i]);if(r)return r;}return null;})(sympBody);if(f&&f.focus)f.focus();}
function sympRow(t,k,ct,cc){var x=sympEl('button','symrow'+(t==ct&&k==cc?' symsel':'')),i=sympTile(t,k),n=sympName(t,k);x.setAttribute('type','button');x.dataset.code=k;x.dataset.tab=t;x.setAttribute('aria-label',sympLabel(t,k));if(t==ct&&k==cc)x.setAttribute('aria-current','true');
x.appendChild(i||sympEl('span','symtile symnone'));x.appendChild(sympEl('span','symcode',t+k));x.appendChild(sympEl('span','symname',n||'(no name)'));
if(k=='~'){x.setAttribute('disabled','disabled');x.setAttribute('title','The node does not accept this code');}else x.addEventListener('click',function(){sympPick(t,k);});return x;}
function sympRender(ft){var b=sympBody,ct=sympB.dataset.t,cc=sympB.dataset.c,tabs,names,keys,i,k,r,g,t,x,ch,tb,q,lo,s;if(!b)return;b.textContent='';
q=sympEl('input','symq');q.setAttribute('type','search');q.setAttribute('id','symq');q.setAttribute('aria-label','Search symbol by name');q.setAttribute('placeholder','Search by name');q.value=sympQ;
q.addEventListener('input',function(){sympQ=q.value;sympRender(0);var n=document.getElementById?document.getElementById('symq'):null;if(n&&n.focus){n.focus();if(n.setSelectionRange)n.setSelectionRange(n.value.length,n.value.length);}});b.appendChild(q);
tabs=sympEl('div','symtabs');names=['Most used','Primary (/)','Alternate (\\)','Overlay (0-9 A-Z)'];keys=['top','pri','sec','ov'];
for(i=0;i<4;i++){x=sympEl('button','symtab',names[i]);x.setAttribute('type','button');x.dataset.tab=keys[i];x.setAttribute('aria-pressed',!sympQ&&sympTb==keys[i]?'true':'false');(function(key){x.addEventListener('click',function(){sympTab(key);});})(keys[i]);if(ft&&sympTb==keys[i])tb=x;tabs.appendChild(x);}
b.appendChild(tabs);
if(sympQ){lo=sympQ.toLowerCase();g=sympEl('div','symlist');for(r=0;r<2;r++)for(t=r?'\\':'/',i=33;i<=125;i++){k=String.fromCharCode(i);if(sympName(t,k).toLowerCase().indexOf(lo)>=0)g.appendChild(sympRow(t,k,ct,cc));}
if(!g.children.length)g.appendChild(sympEl('p','symnone','No symbol name contains "'+sympQ+'".'));b.appendChild(g);}
else if(sympTb=='top'){g=sympEl('div','symgrid');s=typeof SYMTOP=='string'?SYMTOP:'';for(i=0;i+1<s.length;i+=2){t=s.charAt(i);k=s.charAt(i+1);x=sympEl('button','symt'+(t==ct&&k==cc?' symsel':''));x.setAttribute('type','button');x.dataset.code=k;x.dataset.tab=t;x.setAttribute('aria-label',sympLabel(t,k));x.setAttribute('title',sympName(t,k)||t+k);if(t==ct&&k==cc)x.setAttribute('aria-current','true');x.appendChild(sympTile(t,k));(function(a,c){x.addEventListener('click',function(){sympPick(a,c);});})(t,k);g.appendChild(x);}
b.appendChild(g);b.appendChild(sympEl('p','symhint','The 32 symbols most used on the MeshCom map. Every other symbol: Primary, Alternate, Overlay or the search.'));}
else{if(sympTb=='ov'){r=sympEl('div','symovrow');for(i=0;i<36;i++){ch=String.fromCharCode(i<10?48+i:55+i);x=sympEl('button','symovb',ch);x.setAttribute('type','button');x.dataset.ov=ch;x.setAttribute('aria-pressed',sympO==ch?'true':'false');x.setAttribute('aria-label','overlay '+ch);(function(v){x.addEventListener('click',function(){sympOv(v);});})(ch);r.appendChild(x);}b.appendChild(r);}
t=sympTb=='pri'?'/':sympTb=='sec'?'\\':sympO;g=sympEl('div','symlist');for(i=33;i<=126;i++)g.appendChild(sympRow(t,String.fromCharCode(i),ct,cc));b.appendChild(g);}
b.appendChild(sympEl('p','symcred','Symbols: aprs-symbols by Heikki Hannikainen OH7LZB and contributors (github.com/hessu/aprs-symbols), CC BY-SA 2.0. Names: aprs-symbol-index (github.com/hessu/aprs-symbol-index), CC BY-SA 4.0.'));
if(tb)tb.focus();}
function sympOpen(){var b=document.getElementById('symbtn'),t,h,c,w,x;if(!b)return;sympClose(1);sympB=b;t=b.dataset.t;sympQ='';sympTb=sympIdx(t,b.dataset.c)>=0&&(t=='/'||t=='\\')?'top':t=='/'?'pri':t=='\\'?'sec':'ov';if(sympTb=='ov')sympO=t;
w=sympEl('div','symback');sympD=sympEl('div','symdlg');sympD.setAttribute('role','dialog');sympD.setAttribute('aria-modal','true');sympD.setAttribute('aria-labelledby','symttl');
h=sympEl('div','symhead');x=sympEl('h2','','Select APRS Symbol');x.setAttribute('id','symttl');h.appendChild(x);
c=sympEl('button','symclose','Close');c.setAttribute('type','button');c.dataset.close='1';c.addEventListener('click',function(){sympClose();});h.appendChild(c);
sympD.appendChild(h);sympBody=sympEl('div','symbody');sympD.appendChild(sympBody);
sympD.addEventListener('keydown',function(e){var f,i;if(e.key=='Escape'){e.preventDefault();sympClose();}else if(e.key=='Tab'&&sympD.querySelectorAll){f=sympD.querySelectorAll('button:not([disabled]),input');if(f.length){i=f[e.shiftKey?0:f.length-1];if(document.activeElement==i){e.preventDefault();f[e.shiftKey?f.length-1:0].focus();}}}});
w.appendChild(sympD);w.dataset.back='1';document.body.appendChild(w);sympD.parent=w;sympRender(1);c.focus();}
function sympClose(q){var w=sympD&&sympD.parent;if(w)w.remove();sympD=null;sympBody=null;if(!q&&sympB&&sympB.focus)sympB.focus();}
function sympPick(t,c){var b=sympB,pc,ps,m;sympClose();setvalue('symid',t,false,function(r){if(r&&r.returncode==0){b.dataset.t=t;sympDraw();}if(r&&r.returncode==0)setvalue('symcd',c,false,function(r2){if(r2&&r2.returncode==0){b.dataset.t=t;b.dataset.c=c;sympDraw();pc=document.getElementById('poscard');ps=pc&&pc.dataset.pos;m=ps&&/^(\d{4}\.\d\d[NS])(.)(\d{5}\.\d\d[EW])(.)$/.exec(ps);if(m){pc.dataset.pos=m[1]+t+m[3]+c;if(typeof posbR=='function')posbR();}}});});}
// SYMPICK-JS-END
