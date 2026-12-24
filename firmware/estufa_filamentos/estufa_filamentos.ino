/*
  ESTUFA DE FILAMENTOS (PLA / PETG / ABS)  -  versao 1.5
  ESP32 DOIT + DHT22 + modulo rele + lampada halogena + termostato KSD301

  NOVO NA 1.2: sincronizacao com a nuvem (Supabase). A placa publica o estado
  a cada 5 s e busca comandos. O painel web funciona de qualquer lugar, sem
  depender da rede local. O painel local (http://IP-da-placa) continua existindo.

  Gravacao pelo cabo so na PRIMEIRA vez. Depois:
    - Configuracoes (WiFi, rele, webhook, nuvem, senha):  /config
    - Atualizar firmware: pelo painel na nuvem (comando OTA com a URL do .bin),
      pelo navegador em /update, ou pela Arduino IDE (porta de rede "estufa")
    - Sem WiFi? A placa cria a rede "Estufa-Setup" (senha = senha do admin,
      padrao estufa2026) e abre a tela de configuracao em http://192.168.4.1/config
    - Usuario das telas protegidas: admin  |  senha padrao: estufa2026

  Arduino IDE, antes da PRIMEIRA gravacao:
    Placa: "ESP32 Dev Module"
    Ferramentas > Partition Scheme: "Minimal SPIFFS (1.9MB APP with OTA/190KB SPIFFS)"
    Bibliotecas: "DHT sensor library" (Adafruit) + "Adafruit Unified Sensor"

  Seguranca embutida:
    - Controle roda dentro do ESP32 (nucleo 1). Nuvem roda no nucleo 0 e nunca bloqueia o controle
    - Sem WiFi ou sem internet a estufa continua controlando normalmente
    - Sensor falhou 5 leituras seguidas: desliga tudo
    - Passou de TEMP_MAX_SEGURANCA: desliga tudo
    - Fim do timer: desliga
    - Durante qualquer atualizacao de firmware: desliga
    - Ao ligar (ou apos queda de energia) a estufa comeca PARADA
    - Rele nao religa antes de CICLO_MIN_RELE_MS
    - O termostato KSD301 em serie com a lampada e a protecao fisica final
*/

#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <Preferences.h>
#include <DHT.h>
#include <esp_wifi.h>

// ================= CONFIGURACAO FIXA =================
const char* VERSAO       = "1.5";
const char* HOSTNAME     = "estufa";
const char* AP_NOME      = "Estufa-Setup";
const char* SENHA_PADRAO = "estufa2026";

// WiFi inicial (opcional: pode configurar depois pela rede Estufa-Setup)
const char* WIFI_SSID_INICIAL = "SUA_REDE";
const char* WIFI_PASS_INICIAL = "SUA_SENHA";

// Nuvem (Supabase). Ja preenchido para o projeto DB-CRM.
const char* NUVEM_URL_INICIAL   = "https://ccenxfyqwtfpexltuwrn.supabase.co";
const char* NUVEM_CHAVE_INICIAL = "eyJhbGciOiJIUzI1NiIsInR5cCI6IkpXVCJ9.eyJpc3MiOiJzdXBhYmFzZSIsInJlZiI6ImNjZW54Znlxd3RmcGV4bHR1d3JuIiwicm9sZSI6ImFub24iLCJpYXQiOjE3NTMyNzE1MTMsImV4cCI6MjA2ODg0NzUxM30.6un31sODuCyd5Dz_pR_kn656k74jjh5CNAfF0YteT7I";
const char* NUVEM_TOKEN_INICIAL = "8d74ba095283a08ef234840bda8891d9";
const unsigned long NUVEM_INTERVALO_MS = 5000;

#define PIN_DHT   4
#define PIN_RELE  26
#define PIN_SENSOR_VCC 15   // alimenta o DHT22 por este pino (3,3 V), liberando o pino 3V3 para o rele
#define DHTTYPE   DHT22

const float TEMP_MAX_SEGURANCA        = 78.0;
const float HISTERESE                 = 1.5;
const unsigned long CICLO_MIN_RELE_MS = 15000;

struct Perfil { const char* nome; float temp; uint16_t minutos; };
Perfil perfis[] = {
  {"PLA",  45, 300},
  {"PETG", 65, 300},
  {"ABS",  70, 300},
};
// =====================================================

Preferences prefs;
String cfgSsid, cfgPass, cfgWebhook, cfgSenha, cfgNuvemUrl, cfgNuvemChave, cfgNuvemToken;
bool cfgReleLow = true;

DHT dht(PIN_DHT, DHTTYPE);
WebServer server(80);
DNSServer dns;

// estado principal (escrito pelo loop / nucleo 1)
volatile bool rodando = false;
volatile bool lampadaLigada = false;
volatile bool atualizando = false;
bool apAtivo = false;
String perfilAtual = "-";
String status = "Parada";
volatile float alvo = 0;
unsigned long fimMs = 0;
unsigned long ultimaTrocaRele = 0;
unsigned long ultimaLeitura = 0;
unsigned long ultimoHist = 0;
unsigned long ultimaChecagemWifi = 0;
unsigned long ultimaTentativaWifi = 0;
unsigned long semWifiDesde = 0;
volatile float tempAtual = NAN, umidAtual = NAN;
uint8_t falhasSensor = 0;

const int HIST_N = 240;
float histT[HIST_N], histH[HIST_N];
int histIdx = 0, histCount = 0;

// ponte nuvem <-> loop (produtor unico / consumidor unico)
struct ComandoNuvem { long id; char acao[12]; char perfil[12]; float temp; long minutos; char extra[200]; };
ComandoNuvem cmdNuvem;
volatile bool cmdNuvemPendente = false;      // nuvem escreve, loop consome
struct ConfirmacaoNuvem { long id; bool ok; char resultado[60]; };
ConfirmacaoNuvem confNuvem;
volatile bool confNuvemPendente = false;     // loop escreve, nuvem consome
volatile bool nuvemSincronizarAgora = false;
volatile bool nuvemOk = false;
volatile unsigned long nuvemUltimaOk = 0;
volatile unsigned long nuvemViva = 0;        // a tarefa da nuvem marca a cada volta
const unsigned long NUVEM_TRAVADA_MS = 90000;
String nuvemErro = "";

// ---------- utilidades ----------
String num(float v) { return isnan(v) ? String("null") : String(v, 1); }

String esc(const String& s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '&') o += "&amp;";
    else if (c == '<') o += "&lt;";
    else if (c == '>') o += "&gt;";
    else if (c == '"') o += "&quot;";
    else if (c == '\'') o += "&#39;";
    else o += c;
  }
  return o;
}

String jsonEsc(const String& s) {
  String o;
  for (size_t i = 0; i < s.length(); i++) {
    char c = s[i];
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c >= 32) o += c;
  }
  return o;
}

bool nuvemConfigurada() { return cfgNuvemUrl.length() > 8 && cfgNuvemChave.length() > 8 && cfgNuvemToken.length() > 8; }

void carregarConfig() {
  prefs.begin("estufa", false);
  cfgSsid       = prefs.getString("ssid", "");
  cfgPass       = prefs.getString("pass", "");
  cfgWebhook    = prefs.getString("hook", "");
  cfgSenha      = prefs.getString("senha", SENHA_PADRAO);
  cfgReleLow    = prefs.getBool("rlow", true);
  cfgNuvemUrl   = prefs.getString("nurl", NUVEM_URL_INICIAL);
  cfgNuvemChave = prefs.getString("nkey", NUVEM_CHAVE_INICIAL);
  cfgNuvemToken = prefs.getString("ntok", NUVEM_TOKEN_INICIAL);
  prefs.end();
  if (cfgSsid.length() == 0 && String(WIFI_SSID_INICIAL) != "SUA_REDE") {
    cfgSsid = WIFI_SSID_INICIAL;
    cfgPass = WIFI_PASS_INICIAL;
  }
  if (cfgSenha.length() < 8) cfgSenha = SENHA_PADRAO;
  while (cfgNuvemUrl.endsWith("/")) cfgNuvemUrl.remove(cfgNuvemUrl.length() - 1);
}

void salvarConfig() {
  prefs.begin("estufa", false);
  prefs.putString("ssid", cfgSsid);
  prefs.putString("pass", cfgPass);
  prefs.putString("hook", cfgWebhook);
  prefs.putString("senha", cfgSenha);
  prefs.putBool("rlow", cfgReleLow);
  prefs.putString("nurl", cfgNuvemUrl);
  prefs.putString("nkey", cfgNuvemChave);
  prefs.putString("ntok", cfgNuvemToken);
  prefs.end();
}

void escreverRele(bool on) {
  // Modulo de rele alimentado em 3,3 V (pino 3V3): nivel HIGH = VCC do modulo = desligado de verdade.
  // (Com o modulo em 5 V, nem HIGH nem pino solto desligam: a ESP32 so chega a 3,3 V.)
  pinMode(PIN_RELE, OUTPUT);
  bool nivel = cfgReleLow ? !on : on;
  digitalWrite(PIN_RELE, nivel ? HIGH : LOW);
}

void desligarJa() {
  lampadaLigada = false;
  ultimaTrocaRele = millis();
  escreverRele(false);
}

void setLampada(bool on) {
  if (on == lampadaLigada) return;
  if (!on) { desligarJa(); return; }
  if (ultimaTrocaRele != 0 && millis() - ultimaTrocaRele < CICLO_MIN_RELE_MS) return;
  lampadaLigada = true;
  ultimaTrocaRele = millis();
  escreverRele(true);
}

String ipAtual() {
  if (WiFi.status() == WL_CONNECTED) return WiFi.localIP().toString();
  if (apAtivo) return WiFi.softAPIP().toString();
  return "";
}

long restanteSegundos() {
  if (!rodando) return 0;
  long r = (long)(fimMs - millis()) / 1000;
  return r < 0 ? 0 : r;
}

void notificar(const String& evento) {
  if (cfgWebhook.length() == 0 || WiFi.status() != WL_CONNECTED) return;
  String body = "{\"evento\":\"" + evento + "\",\"status\":\"" + jsonEsc(status) +
                "\",\"perfil\":\"" + jsonEsc(perfilAtual) + "\",\"temp\":" + num(tempAtual) +
                ",\"umid\":" + num(umidAtual) + ",\"ip\":\"" + ipAtual() + "\"}";
  HTTPClient http;
  WiFiClientSecure seguro;
  WiFiClient simples;
  bool ok;
  if (cfgWebhook.startsWith("https")) { seguro.setInsecure(); ok = http.begin(seguro, cfgWebhook); }
  else { ok = http.begin(simples, cfgWebhook); }
  if (!ok) return;
  http.addHeader("Content-Type", "application/json");
  http.setTimeout(4000);
  http.POST(body);
  http.end();
}

void parar(const String& motivo, const String& evento) {
  rodando = false;
  desligarJa();
  status = motivo;
  Serial.println("PARADA: " + motivo);
  nuvemSincronizarAgora = true;
  notificar(evento);
}

void prepararAtualizacao() {
  atualizando = true;
  rodando = false;
  desligarJa();
  status = "Atualizando firmware";
}

// inicia uma secagem. Retorna "" se ok, ou a mensagem de erro
String iniciarSecagem(const String& perfilOuVazio, float t, long m) {
  if (atualizando) return "atualizando firmware";
  String nome = "Custom";
  if (perfilOuVazio.length()) {
    String p = perfilOuVazio; p.toUpperCase();
    bool achou = false;
    for (auto& pf : perfis) if (p == pf.nome) { t = pf.temp; m = pf.minutos; nome = pf.nome; achou = true; }
    if (!achou) return "perfil invalido";
  }
  if (t < 30 || t > 75 || m < 10 || m > 1440) return "parametros invalidos";
  alvo = t; perfilAtual = nome;
  fimMs = millis() + (unsigned long)m * 60000UL;
  rodando = true; status = "Secando";
  nuvemSincronizarAgora = true;
  notificar("inicio");
  return "";
}

// ---------- WiFi ----------
// Atualizacao pela internet: se o nome/senha do WiFi estavam so no arquivo antigo,
// recupera da memoria do proprio WiFi do ESP32 e guarda nas configuracoes.
void recuperarWifi() {
  if (cfgSsid.length()) return;
  wifi_config_t c;
  memset(&c, 0, sizeof(c));
  if (esp_wifi_get_config(WIFI_IF_STA, &c) != ESP_OK) return;
  char ss[33] = {0}, pw[65] = {0};
  memcpy(ss, c.sta.ssid, 32);
  memcpy(pw, c.sta.password, 64);
  if (ss[0] == 0) return;
  cfgSsid = ss; cfgPass = pw;
  prefs.begin("estufa", false);
  prefs.putString("ssid", cfgSsid);
  prefs.putString("pass", cfgPass);
  prefs.end();
  Serial.println("WiFi recuperado: " + cfgSsid);
}

void ligarAP() {
  if (apAtivo) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_NOME, cfgSenha.c_str());
  dns.start(53, "*", WiFi.softAPIP());
  apAtivo = true;
  Serial.println(String("Rede de configuracao ligada: ") + AP_NOME + "  ->  http://" + WiFi.softAPIP().toString() + "/config");
}

void desligarAP() {
  if (!apAtivo) return;
  dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  apAtivo = false;
  Serial.println("Rede de configuracao desligada");
}

void gerenciarWifi() {
  if (millis() - ultimaChecagemWifi < 1000) return;
  ultimaChecagemWifi = millis();
  bool conectado = WiFi.status() == WL_CONNECTED;

  if (conectado) {
    if (semWifiDesde != 0) {
      semWifiDesde = 0;
      Serial.print("WiFi conectado. IP: "); Serial.println(WiFi.localIP());
      nuvemSincronizarAgora = true;
      notificar("online");
    }
    if (apAtivo && WiFi.softAPgetStationNum() == 0) desligarAP();
    return;
  }

  if (semWifiDesde == 0) semWifiDesde = millis();
  bool alguemNoAP = apAtivo && WiFi.softAPgetStationNum() > 0;
  if (cfgSsid.length() && !alguemNoAP && millis() - ultimaTentativaWifi > 15000) {
    ultimaTentativaWifi = millis();
    WiFi.begin(cfgSsid.c_str(), cfgPass.c_str());
  }
  if (!apAtivo && (cfgSsid.length() == 0 || millis() - semWifiDesde > 60000)) ligarAP();
}

// ---------- controle ----------
void lerSensor() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();
  if (isnan(t) || isnan(h)) {
    if (falhasSensor < 255) falhasSensor++;
    if (falhasSensor >= 5) { tempAtual = NAN; umidAtual = NAN; }
  } else {
    falhasSensor = 0;
    tempAtual = t;
    umidAtual = h;
  }
}

void controle() {
  if (!rodando || atualizando) { setLampada(false); return; }

  if (isnan(tempAtual)) {
    if (falhasSensor >= 5) parar("Falha no sensor", "falha_sensor");
    else setLampada(false);
    return;
  }
  if (tempAtual >= TEMP_MAX_SEGURANCA) { parar("Superaquecimento", "superaquecimento"); return; }
  if ((long)(millis() - fimMs) >= 0)   { parar("Concluida", "concluida"); return; }

  if (tempAtual < alvo - HISTERESE) setLampada(true);
  else if (tempAtual >= alvo)       setLampada(false);
}

void gravarHistorico() {
  histT[histIdx] = isnan(tempAtual) ? 0 : tempAtual;
  histH[histIdx] = isnan(umidAtual) ? 0 : umidAtual;
  histIdx = (histIdx + 1) % HIST_N;
  if (histCount < HIST_N) histCount++;
}

// executa no loop (nucleo 1) o comando que a nuvem recebeu
void executarComandoNuvem() {
  if (!cmdNuvemPendente) return;
  ComandoNuvem c = cmdNuvem;
  cmdNuvemPendente = false;
  String acao = c.acao;
  String res = "";
  bool ok = true;
  if (acao == "iniciar") {
    res = iniciarSecagem(String(c.perfil), c.temp, c.minutos);
    ok = res.length() == 0;
    if (ok) res = "secagem iniciada";
  } else if (acao == "parar") {
    if (rodando) parar("Parada pelo painel", "parada_manual");
    res = "parada";
  } else if (acao == "ota") {
    return;  // a propria tarefa da nuvem cuida do OTA e da confirmacao
  } else {
    ok = false; res = "acao desconhecida";
  }
  confNuvem.id = c.id; confNuvem.ok = ok;
  strncpy(confNuvem.resultado, res.c_str(), sizeof(confNuvem.resultado) - 1);
  confNuvem.resultado[sizeof(confNuvem.resultado) - 1] = 0;
  confNuvemPendente = true;
  Serial.println("Comando da nuvem #" + String(c.id) + " " + acao + ": " + res);
}

// ---------- nuvem (tarefa no nucleo 0) ----------
WiFiClientSecure clienteNuvem;

int nuvemPost(const String& funcao, const String& body, String& resposta) {
  HTTPClient http;
  http.setConnectTimeout(5000);
  http.setTimeout(8000);
  http.setReuse(true);
  if (!http.begin(clienteNuvem, cfgNuvemUrl + "/rest/v1/rpc/" + funcao)) return -1;
  http.addHeader("Content-Type", "application/json");
  http.addHeader("apikey", cfgNuvemChave);
  http.addHeader("Authorization", "Bearer " + cfgNuvemChave);
  int code = http.POST(body);
  // 204 vem sem corpo e sem tamanho: ler travaria ate o servidor fechar a conexao
  resposta = (code > 0 && code != 204) ? http.getString() : String("");
  http.end();
  return code;
}

// resposta da rpc vem como string JSON: "id;acao;perfil;temp;minutos;extra"
bool parsearComando(String r, ComandoNuvem& c) {
  r.trim();
  if (r.startsWith("\"")) r.remove(0, 1);
  if (r.endsWith("\"")) r.remove(r.length() - 1);
  if (r.length() == 0 || r == "null") return false;
  String campo[6];
  int ini = 0;
  for (int i = 0; i < 5; i++) {
    int p = r.indexOf(';', ini);
    if (p < 0) return false;
    campo[i] = r.substring(ini, p);
    ini = p + 1;
  }
  campo[5] = r.substring(ini);
  memset(&c, 0, sizeof(c));
  c.id = campo[0].toInt();
  if (c.id <= 0) return false;
  strncpy(c.acao, campo[1].c_str(), sizeof(c.acao) - 1);
  strncpy(c.perfil, campo[2].c_str(), sizeof(c.perfil) - 1);
  c.temp = campo[3].length() ? campo[3].toFloat() : 0;
  c.minutos = campo[4].length() ? campo[4].toInt() : 0;
  strncpy(c.extra, campo[5].c_str(), sizeof(c.extra) - 1);
  return true;
}

void nuvemConfirmar(long id, bool ok, const String& resultado) {
  String body = "{\"p_token\":\"" + cfgNuvemToken + "\",\"p_id\":" + String(id) + ",\"p_ok\":" + (ok ? "true" : "false") +
                ",\"p_resultado\":\"" + jsonEsc(resultado) + "\"}";
  String r;
  nuvemPost("estufa_confirmar", body, r);
}

bool otaDesdeUrl(const String& url, String& erro) {
  WiFiClientSecure c; c.setInsecure();
  HTTPClient h;
  h.setConnectTimeout(8000);
  h.setTimeout(20000);
  h.setFollowRedirects(HTTPC_FORCE_FOLLOW_REDIRECTS);
  if (!h.begin(c, url)) { erro = "url invalida"; return false; }
  int code = h.GET();
  if (code != 200) { erro = "download http " + String(code); h.end(); return false; }
  int len = h.getSize();
  if (!Update.begin(len > 0 ? (size_t)len : UPDATE_SIZE_UNKNOWN)) { erro = "sem espaco para a atualizacao"; h.end(); return false; }
  size_t gravado = Update.writeStream(*h.getStreamPtr());
  bool fim = Update.end(true);
  h.end();
  if (!fim || (len > 0 && gravado != (size_t)len)) { erro = "gravacao incompleta (" + String(gravado) + " bytes)"; return false; }
  return true;
}

void sincronizarNuvem() {
  if (!nuvemConfigurada() || WiFi.status() != WL_CONNECTED) return;
  if (cmdNuvemPendente) return;  // o loop ainda nao executou o ultimo comando; nao busca outro (evita perder comando)

  // 1) confirmacao pendente de um comando ja executado pelo loop
  if (confNuvemPendente) {
    ConfirmacaoNuvem cf = confNuvem;
    confNuvemPendente = false;
    nuvemConfirmar(cf.id, cf.ok, cf.resultado);
  }

  // 2) publica estado e recebe o proximo comando
  String body = "{\"p_token\":\"" + cfgNuvemToken + "\",\"p_temp\":" + num(tempAtual) + ",\"p_umid\":" + num(umidAtual) +
                ",\"p_rodando\":" + (rodando ? "true" : "false") + ",\"p_lampada\":" + (lampadaLigada ? "true" : "false") +
                ",\"p_status\":\"" + jsonEsc(status) + "\",\"p_perfil\":\"" + jsonEsc(perfilAtual) + "\",\"p_alvo\":" + String(alvo, 0) +
                ",\"p_restante\":" + String(restanteSegundos()) + ",\"p_ip\":\"" + ipAtual() + "\",\"p_versao\":\"" + VERSAO + "\"}";
  String resposta;
  int code = nuvemPost("estufa_publicar", body, resposta);
  if (code != 200) {
    nuvemOk = false;
    nuvemErro = code > 0 ? ("http " + String(code) + " " + resposta.substring(0, 80)) : "sem conexao com a nuvem";
    return;
  }
  nuvemOk = true;
  nuvemUltimaOk = millis();
  nuvemErro = "";

  ComandoNuvem c;
  if (!parsearComando(resposta, c)) return;

  if (String(c.acao) == "ota") {
    if (rodando || atualizando) { nuvemConfirmar(c.id, false, rodando ? "pare a secagem antes de atualizar" : "ja atualizando"); return; }
    prepararAtualizacao();
    Serial.println("OTA pela nuvem: " + String(c.extra));
    String erro;
    bool ok = otaDesdeUrl(String(c.extra), erro);
    nuvemConfirmar(c.id, ok, ok ? "firmware gravado, reiniciando" : erro);
    if (ok) { delay(500); ESP.restart(); }
    nuvemViva = millis();
    atualizando = false;
    status = "Parada";
    return;
  }

  cmdNuvem = c;
  cmdNuvemPendente = true;
  nuvemSincronizarAgora = true;  // depois de executar, publica logo o estado novo
}

// O token inicial fica visivel no arquivo publico. Na primeira conexao a placa cria
// um token proprio, registra no banco e o inicial deixa de valer.
// O novo e guardado ANTES do envio: se a resposta se perder, repete com o mesmo.
void trocarTokenInicial() {
  if (cfgNuvemToken != NUVEM_TOKEN_INICIAL || !nuvemConfigurada() || WiFi.status() != WL_CONNECTED) return;
  prefs.begin("estufa", false);
  String novo = prefs.getString("npend", "");
  if (novo.length() != 32) {
    novo = "";
    char b[9];
    for (int i = 0; i < 4; i++) { snprintf(b, sizeof(b), "%08lx", (unsigned long)esp_random()); novo += b; }
    prefs.putString("npend", novo);
  }
  prefs.end();
  String resp;
  int code = nuvemPost("estufa_trocar_token", "{\"p_token\":\"" + cfgNuvemToken + "\",\"p_novo\":\"" + novo + "\"}", resp);
  if (code != 200 || resp.indexOf("true") < 0) return;
  cfgNuvemToken = novo;
  prefs.begin("estufa", false);
  prefs.putString("ntok", novo);
  prefs.end();
  Serial.println("Token da nuvem trocado");
}

void tarefaNuvem(void*) {
  clienteNuvem.setInsecure();
  unsigned long ultima = 0;
  for (;;) {
    nuvemViva = millis();
    if (nuvemSincronizarAgora || millis() - ultima >= NUVEM_INTERVALO_MS) {
      if (nuvemSincronizarAgora && cmdNuvemPendente) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }  // espera o loop executar
      nuvemSincronizarAgora = false;
      ultima = millis();
      trocarTokenInicial();
      sincronizarNuvem();
    }
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}

// ---------- paginas ----------
const char ESTILO[] = R"CSS(<style>
body{font-family:system-ui,sans-serif;background:#f5f6f8;color:#1d2433;margin:0;padding:16px}
.wrap{max-width:520px;margin:auto}h1{font-size:20px;margin:0 0 12px}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.card{background:#fff;border:1px solid #e3e6ec;border-radius:12px;padding:14px;margin-top:10px}
.grid .card{margin-top:0}.big{font-size:32px;font-weight:700}
.lbl{font-size:12px;color:#6b7385;text-transform:uppercase;letter-spacing:.04em}
.btns{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:10px}
button{border:0;border-radius:10px;padding:12px;font-size:15px;font-weight:600;cursor:pointer;background:#2563eb;color:#fff}
button.stop{background:#dc2626;width:100%;margin-top:8px}
.row{display:flex;gap:8px;margin-top:8px}
input{flex:1;padding:10px;border:1px solid #d5d9e2;border-radius:10px;font-size:15px;min-width:0;box-sizing:border-box}
label{display:block;font-size:13px;color:#6b7385;margin:10px 0 4px}
.full{width:100%}.ok{color:#15803d;font-weight:600}.muted{color:#6b7385;font-size:13px}
a{color:#2563eb}canvas{width:100%;height:160px}
</style>)CSS";

const char PAINEL[] = R"HTML(<div class="wrap">
<h1>Estufa de Filamentos</h1>
<div class="grid">
<div class="card"><div class="lbl">Temperatura</div><div class="big" id="vt">--</div></div>
<div class="card"><div class="lbl">Umidade</div><div class="big" id="vh">--</div></div>
</div>
<div class="card"><div class="lbl">Status</div>
<div id="st" style="font-size:18px;font-weight:600">--</div>
<div id="info" class="muted" style="margin-top:4px"></div>
<div id="nv" class="muted" style="margin-top:4px"></div></div>
<div class="card"><div class="lbl">Iniciar secagem</div>
<div class="btns"><button onclick="go('p=PLA')">PLA 45&deg;</button><button onclick="go('p=PETG')">PETG 65&deg;</button><button onclick="go('p=ABS')">ABS 70&deg;</button></div>
<div class="row"><input id="ct" type="number" placeholder="&deg;C (30-75)"><input id="cm" type="number" placeholder="minutos"><button onclick="go('t='+ct.value+'&m='+cm.value)">OK</button></div>
<button class="stop" onclick="fetch('/stop').then(up)">Parar</button></div>
<div class="card"><div class="lbl">Ultimas 2h (vermelho &deg;C, azul %UR)</div><canvas id="cv" width="500" height="160"></canvas></div>
<p class="muted" style="text-align:center"><a href="/config">Configuracoes</a> &middot; <a href="/update">Atualizar firmware</a> &middot; <span id="ver"></span></p>
</div><script>
function go(q){fetch('/start?'+q).then(r=>{if(!r.ok)alert('Parametros invalidos');up()})}
function fmt(s){var a=Math.floor(s/3600),b=Math.floor(s%3600/60);return a+'h'+String(b).padStart(2,'0')}
function draw(A,B){var c=document.getElementById('cv'),x=c.getContext('2d'),W=c.width,H=c.height;x.clearRect(0,0,W,H);
x.strokeStyle='#e3e6ec';x.lineWidth=1;for(var i=0;i<=4;i++){x.beginPath();x.moveTo(0,i*H/4);x.lineTo(W,i*H/4);x.stroke()}
function L(d,col){if(d.length<2)return;x.strokeStyle=col;x.lineWidth=2;x.beginPath();
d.forEach(function(v,i){var px=i*W/(d.length-1),py=H-(v/100)*H;i?x.lineTo(px,py):x.moveTo(px,py)});x.stroke()}
L(A,'#dc2626');L(B,'#2563eb')}
function up(){fetch('/api').then(r=>r.json()).then(d=>{
document.getElementById('vt').textContent=d.temp==null?'--':d.temp.toFixed(1)+'\u00b0C';
document.getElementById('vh').textContent=d.umid==null?'--':d.umid.toFixed(0)+'%';
document.getElementById('st').textContent=d.status+(d.lampada?' \u00b7 lampada ligada':'');
document.getElementById('info').textContent=d.rodando?('Perfil '+d.perfil+' \u00b7 alvo '+d.alvo+'\u00b0C \u00b7 faltam '+fmt(d.restante)):'';
document.getElementById('nv').textContent='Nuvem: '+(d.nuvem.ok?('ok, ha '+d.nuvem.ha+'s'):(d.nuvem.erro||'desligada'));
document.getElementById('ver').textContent='v'+d.versao+' \u00b7 '+d.ip;
draw(d.histT,d.histH)})}
setInterval(up,3000);up();
</script>)HTML";

String inicioPagina(const char* titulo) {
  String h = "<!doctype html><html lang=\"pt-br\"><head><meta charset=\"utf-8\">"
             "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>";
  h += titulo;
  h += "</title>";
  h += ESTILO;
  h += "</head><body>";
  return h;
}

bool autorizado() {
  if (server.authenticate("admin", cfgSenha.c_str())) return true;
  server.requestAuthentication(BASIC_AUTH, "Estufa", "Usuario admin e a senha da estufa");
  return false;
}

void handleRoot() {
  String h = inicioPagina("Estufa de Filamentos");
  h += PAINEL;
  h += "</body></html>";
  server.send(200, "text/html; charset=utf-8", h);
}

void handleApi() {
  String j = "{";
  j += "\"temp\":" + num(tempAtual) + ",\"umid\":" + num(umidAtual);
  j += ",\"rodando\":" + String(rodando ? "true" : "false");
  j += ",\"lampada\":" + String(lampadaLigada ? "true" : "false");
  j += ",\"status\":\"" + jsonEsc(status) + "\",\"perfil\":\"" + jsonEsc(perfilAtual) + "\"";
  j += ",\"alvo\":" + String(alvo, 0) + ",\"restante\":" + String(restanteSegundos());
  j += ",\"versao\":\"" + String(VERSAO) + "\",\"ip\":\"" + ipAtual() + "\"";
  j += ",\"nuvem\":{\"ok\":" + String(nuvemOk ? "true" : "false") + ",\"ha\":" + String(nuvemUltimaOk ? (millis() - nuvemUltimaOk) / 1000 : 0) +
       ",\"erro\":\"" + jsonEsc(nuvemConfigurada() ? nuvemErro : "nao configurada") + "\"}";
  int inicio = (histCount < HIST_N) ? 0 : histIdx;
  j += ",\"histT\":[";
  for (int i = 0; i < histCount; i++) { if (i) j += ","; j += String(histT[(inicio + i) % HIST_N], 1); }
  j += "],\"histH\":[";
  for (int i = 0; i < histCount; i++) { if (i) j += ","; j += String(histH[(inicio + i) % HIST_N], 0); }
  j += "]}";
  server.send(200, "application/json", j);
}

void handleStart() {
  String erro;
  if (server.hasArg("p")) erro = iniciarSecagem(server.arg("p"), 0, 0);
  else erro = iniciarSecagem("", server.arg("t").toFloat(), server.arg("m").toInt());
  if (erro == "atualizando firmware") { server.send(409, "text/plain", "Atualizando firmware"); return; }
  if (erro.length()) { server.send(400, "text/plain", "Parametros invalidos"); return; }
  server.send(200, "text/plain", "ok");
}

void handleStop() {
  if (rodando) parar("Parada manual", "parada_manual");
  server.send(200, "text/plain", "ok");
}

void handleConfigGet() {
  if (!autorizado()) return;
  String h = inicioPagina("Configuracoes");
  h += "<div class=\"wrap\"><h1>Configuracoes</h1>";
  if (server.hasArg("ok")) h += "<div class=\"card ok\">Salvo.</div>";
  h += "<div class=\"card\"><div class=\"lbl\">Situacao</div><p>";
  if (WiFi.status() == WL_CONNECTED) h += "Conectada em <b>" + esc(WiFi.SSID()) + "</b>, IP <b>" + WiFi.localIP().toString() + "</b>";
  else h += "Sem WiFi. Rede de configuracao: <b>" + String(AP_NOME) + "</b>";
  h += "<br>Nuvem: <b>" + String(!nuvemConfigurada() ? "nao configurada" : nuvemOk ? "sincronizando" : ("erro: " + esc(nuvemErro))) + "</b>";
  h += "<br><span class=\"muted\">Firmware v" + String(VERSAO) + "</span></p></div>";
  h += "<form method=\"post\" action=\"/config\">";
  h += "<div class=\"card\"><div class=\"lbl\">WiFi (2.4GHz)</div>";
  h += "<label>Nome da rede</label><input class=\"full\" name=\"ssid\" value=\"" + esc(cfgSsid) + "\">";
  h += "<label>Senha da rede (deixe vazio para manter a atual)</label><input class=\"full\" name=\"pass\" type=\"password\">";
  h += "<p class=\"muted\">Ao trocar o WiFi a estufa reinicia e para a secagem.</p></div>";
  h += "<div class=\"card\"><div class=\"lbl\">Rele</div><label style=\"display:flex;gap:8px;align-items:center;color:#1d2433\">";
  h += "<input type=\"checkbox\" name=\"rlow\" value=\"1\" style=\"flex:0\"" + String(cfgReleLow ? " checked" : "") + "> Rele aciona em LOW (padrao)</label>";
  h += "<p class=\"muted\">Se o LED do rele acende com a estufa parada, desmarque e salve.</p></div>";
  h += "<div class=\"card\"><div class=\"lbl\">Nuvem (Supabase)</div>";
  h += "<label>URL do projeto</label><input class=\"full\" name=\"nurl\" value=\"" + esc(cfgNuvemUrl) + "\">";
  h += "<label>Chave anon (vazio = manter)</label><input class=\"full\" name=\"nkey\" type=\"password\">";
  h += "<label>Token do dispositivo (vazio = manter)</label><input class=\"full\" name=\"ntok\" type=\"password\">";
  h += "<p class=\"muted\">Ao mudar a nuvem a estufa reinicia.</p></div>";
  h += "<div class=\"card\"><div class=\"lbl\">Avisos (webhook)</div>";
  h += "<label>URL (ex: webhook do n8n). Vazio = desligado</label><input class=\"full\" name=\"hook\" value=\"" + esc(cfgWebhook) + "\"></div>";
  h += "<div class=\"card\"><div class=\"lbl\">Senha do admin</div>";
  h += "<label>Nova senha (minimo 8 caracteres, vazio = manter)</label><input class=\"full\" name=\"senha\" type=\"password\">";
  h += "<p class=\"muted\">Vale para estas telas, para a rede Estufa-Setup e para gravar pela Arduino IDE.</p></div>";
  h += "<button class=\"full\" style=\"margin-top:10px\">Salvar</button></form>";
  h += "<p class=\"muted\" style=\"text-align:center\"><a href=\"/\">Voltar ao painel</a> &middot; <a href=\"/update\">Atualizar firmware</a></p></div></body></html>";
  server.send(200, "text/html; charset=utf-8", h);
}

void handleConfigPost() {
  if (!autorizado()) return;
  String novoSsid = server.arg("ssid"); novoSsid.trim();
  String novaPass = server.arg("pass");
  String novaSenha = server.arg("senha");
  bool novoRlow = server.hasArg("rlow");
  String novoHook = server.arg("hook"); novoHook.trim();
  String novaNurl = server.arg("nurl"); novaNurl.trim(); while (novaNurl.endsWith("/")) novaNurl.remove(novaNurl.length() - 1);
  String novaNkey = server.arg("nkey"); novaNkey.trim();
  String novoNtok = server.arg("ntok"); novoNtok.trim();

  bool mudouWifi = (novoSsid != cfgSsid) || novaPass.length() > 0;
  bool mudouSenha = novaSenha.length() >= 8 && novaSenha != cfgSenha;
  bool mudouNuvem = (server.hasArg("nurl") && novaNurl != cfgNuvemUrl) || novaNkey.length() > 0 || novoNtok.length() > 0;

  if (novaSenha.length() > 0 && novaSenha.length() < 8) {
    server.send(400, "text/plain; charset=utf-8", "A senha do admin precisa ter pelo menos 8 caracteres. Nada foi salvo.");
    return;
  }

  if (novoRlow != cfgReleLow) {
    desligarJa();
    cfgReleLow = novoRlow;
    desligarJa();
  }
  if (server.hasArg("hook")) cfgWebhook = novoHook;
  if (mudouWifi) { cfgSsid = novoSsid; if (novaPass.length() > 0) cfgPass = novaPass; }
  if (mudouSenha) cfgSenha = novaSenha;
  if (mudouNuvem) {
    if (server.hasArg("nurl")) cfgNuvemUrl = novaNurl;
    if (novaNkey.length() > 0) cfgNuvemChave = novaNkey;
    if (novoNtok.length() > 0) cfgNuvemToken = novoNtok;
  }
  salvarConfig();

  if (mudouWifi || mudouSenha || mudouNuvem) {
    String h = inicioPagina("Reiniciando");
    h += "<div class=\"wrap\"><h1>Salvo. Reiniciando...</h1><div class=\"card\">";
    if (mudouWifi) h += "<p>A estufa vai tentar entrar na rede <b>" + esc(cfgSsid) + "</b>. Volte o celular para essa rede e abra <b>http://estufa.local</b>.</p>"
                        "<p class=\"muted\">Se nao conectar em 1 minuto, a rede Estufa-Setup volta a aparecer.</p>";
    else if (mudouSenha) h += "<p>Senha alterada. Entre de novo com a senha nova.</p>";
    else h += "<p>Configuracao da nuvem alterada.</p>";
    h += "</div></div></body></html>";
    server.send(200, "text/html; charset=utf-8", h);
    rodando = false;
    desligarJa();
    delay(1500);
    ESP.restart();
    return;
  }
  server.sendHeader("Location", "/config?ok=1");
  server.send(303);
}

void handleUpdateGet() {
  if (!autorizado()) return;
  String h = inicioPagina("Atualizar firmware");
  h += "<div class=\"wrap\"><h1>Atualizar firmware</h1><div class=\"card\">"
       "<p>Envie o arquivo <b>.bin</b> gerado na Arduino IDE em <b>Sketch &gt; Exportar binario compilado</b> "
       "(use o que termina em <b>.ino.bin</b>, nao o merged nem o bootloader).</p>"
       "<p class=\"muted\">A lampada desliga durante a atualizacao e a estufa reinicia parada.</p>"
       "<form method=\"post\" action=\"/update\" enctype=\"multipart/form-data\">"
       "<input class=\"full\" type=\"file\" name=\"fw\" accept=\".bin\"><button class=\"full\" style=\"margin-top:10px\">Enviar</button></form>"
       "</div><p class=\"muted\" style=\"text-align:center\"><a href=\"/\">Voltar ao painel</a></p></div></body></html>";
  server.send(200, "text/html; charset=utf-8", h);
}

void handleUpdateFim() {
  if (!autorizado()) return;
  bool ok = !Update.hasError() && Update.isFinished();
  String h = inicioPagina("Atualizacao");
  h += "<div class=\"wrap\"><h1>";
  h += ok ? "Atualizado. Reiniciando...</h1><div class=\"card\"><p>Aguarde uns 20 segundos e abra o painel de novo.</p>"
          : "Falhou</h1><div class=\"card\"><p>O firmware antigo continua. Confira se enviou o arquivo .ino.bin certo.</p>";
  h += "</div></div></body></html>";
  server.sendHeader("Connection", "close");
  server.send(ok ? 200 : 500, "text/html; charset=utf-8", h);
  delay(1000);
  if (ok) ESP.restart();
  atualizando = false;
  status = "Parada";
}

void handleUpdateUpload() {
  if (!server.authenticate("admin", cfgSenha.c_str())) return;
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    prepararAtualizacao();
    Serial.println("Atualizando: " + up.filename);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (Update.write(up.buf, up.currentSize) != up.currentSize) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_END) {
    if (!Update.end(true)) Update.printError(Serial);
  } else if (up.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
  }
}

void handleNaoEncontrado() {
  if (apAtivo && WiFi.status() != WL_CONNECTED) {
    server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/config");
    server.send(302);
    return;
  }
  server.send(404, "text/plain", "Nao encontrado");
}

// ---------- setup / loop ----------
void setup() {
  pinMode(PIN_SENSOR_VCC, OUTPUT);
  digitalWrite(PIN_SENSOR_VCC, HIGH);
  carregarConfig();
  escreverRele(false);
  // o pino do rele e configurado dentro da funcao que liga/desliga
  escreverRele(false);

  Serial.begin(115200);
  Serial.println(String("\nEstufa v") + VERSAO);
  dht.begin();

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  recuperarWifi();
  if (cfgSsid.length()) {
    WiFi.begin(cfgSsid.c_str(), cfgPass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 20000) delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("IP: "); Serial.println(WiFi.localIP());
  } else {
    semWifiDesde = millis();
    ligarAP();
  }

  ArduinoOTA.setHostname(HOSTNAME);
  ArduinoOTA.setPassword(cfgSenha.c_str());
  ArduinoOTA.onStart([]() { prepararAtualizacao(); });
  ArduinoOTA.onError([](ota_error_t e) { atualizando = false; status = "Parada"; });
  ArduinoOTA.begin();
  MDNS.addService("http", "tcp", 80);
  Serial.println(String("Painel local: http://") + HOSTNAME + ".local");

  server.on("/", handleRoot);
  server.on("/api", handleApi);
  server.on("/start", handleStart);
  server.on("/stop", handleStop);
  server.on("/config", HTTP_GET, handleConfigGet);
  server.on("/config", HTTP_POST, handleConfigPost);
  server.on("/update", HTTP_GET, handleUpdateGet);
  server.on("/update", HTTP_POST, handleUpdateFim, handleUpdateUpload);
  server.onNotFound(handleNaoEncontrado);
  server.begin();

  if (nuvemConfigurada()) {
    Serial.println("Nuvem: " + cfgNuvemUrl);
    nuvemSincronizarAgora = true;
    xTaskCreatePinnedToCore(tarefaNuvem, "nuvem", 16384, NULL, 1, NULL, 0);
  } else {
    Serial.println("Nuvem nao configurada (veja /config)");
  }

  if (WiFi.status() == WL_CONNECTED) notificar("online");
}

// se a tarefa da nuvem travar, o botao Parar deixa de chegar: desliga tudo e reinicia
void vigiarNuvem() {
  if (atualizando || nuvemViva == 0) return;
  if ((long)(millis() - nuvemViva) < (long)NUVEM_TRAVADA_MS) return;
  Serial.println("Nuvem travada: desligando e reiniciando");
  rodando = false;
  desligarJa();
  delay(200);
  ESP.restart();
}

void loop() {
  vigiarNuvem();
  ArduinoOTA.handle();
  server.handleClient();
  if (apAtivo) dns.processNextRequest();
  gerenciarWifi();
  executarComandoNuvem();

  if (millis() - ultimaLeitura >= 2500) {
    ultimaLeitura = millis();
    lerSensor();
    controle();
  }

  if (millis() - ultimoHist >= 30000) {
    ultimoHist = millis();
    gravarHistorico();
  }
}
