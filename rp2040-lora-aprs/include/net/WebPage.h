#pragma once

// Page servie sur « / ». Reste en flash. Le tableau de bord complet est dans dashboard/.
static const char WEB_PAGE[] = R"HTML(<!doctype html>
<html lang="fr"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Répéteur</title>
<style>
body{font:16px system-ui,sans-serif;max-width:60em;margin:1em auto;padding:0 1em}
pre{background:#f2f2f2;color:#111;padding:.7em;overflow:auto;max-height:26em}
input{font:inherit;width:60%}button{font:inherit}
</style></head><body>
<h1>Répéteur</h1>
<form id="f"><label for="c">Commande</label> <input id="c" autocomplete="off" maxlength="159" placeholder="help"> <button>Envoyer</button></form>
<pre id="r" aria-live="polite"></pre>
<h2>État</h2><p id="e" role="status"></p><pre id="s"></pre>
<h2>Configuration</h2><button id="g" type="button">Lire</button><pre id="l"></pre>
<script>
const $=i=>document.getElementById(i);
async function get(u,o){const r=await fetch(u,o);const t=await r.text();if(!r.ok)throw Error(t);return t}
async function status(){
  try{$('s').textContent=JSON.stringify(JSON.parse(await get('/status')),null,1);$('e').textContent='Lu à '+new Date().toLocaleTimeString()}
  catch(x){$('e').textContent='Pas de réponse : '+x.message}
  setTimeout(status,10000)}
$('f').onsubmit=async v=>{v.preventDefault();$('r').textContent='...';
  try{$('r').textContent=await get('/',{method:'POST',body:$('c').value})||'(pas de réponse)'}catch(x){$('r').textContent='Erreur : '+x.message}};
$('g').onclick=async()=>{try{$('l').textContent=await get('/config')}catch(x){$('l').textContent='Erreur : '+x.message}};
status();
</script></body></html>
)HTML";
