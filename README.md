# Cardo: xiaozhi sul Cardputer come banco da laboratorio vocale

**Versione 0.1.0-alpha** (2026-12-25). Assistente vocale da banco per il M5Stack Cardputer: chiedi a voce
di leggere un sensore, diagnosticare la scheda o la rete, ascoltare la console di un prototipo, comandare un
condizionatore a infrarossi o scrivere un piccolo script di automazione, e Cardo lo fa con strumenti che
girano sul dispositivo.

> **L'LLM non può confermare da solo.** Ogni azione che agisce sul mondo fisico, cancella dati o lascia
> il firmware si esegue solo dopo che una persona preme **Invio** sul Cardputer.

Progetto sperimentale, non affiliato a M5Stack né al progetto xiaozhi. Si basa su
[78/xiaozhi-esp32](https://github.com/78/xiaozhi-esp32): conserva licenza e attribuzione dell'originale.
Fai sempre un backup prima di flashare.

## Come funziona

```
voce (Ctrl) --> Cardputer: xiaozhi + Cardo -- MQTT/UDP --> server xiaozhi (cloud)
                     |                                         riconoscimento vocale, LLM, sintesi
                     |  strumenti MCP self.lab.*  <-- chiamate dell'LLM
                     +--> Grove (I2C, UART, IR, PWM), LED IR, SD, WiFi, tastiera, schermo
```

- **xiaozhi** ([78/xiaozhi-esp32](https://github.com/78/xiaozhi-esp32)) fa audio, connessione e conversazione.
  Riconoscimento vocale, LLM e voce stanno sul server xiaozhi (xiaozhi.me o un server compatibile):
  **senza rete Cardo non parla**.
- **Cardo** aggiunge al firmware gli strumenti `self.lab.*` (protocollo MCP). L'LLM decide quale
  chiamare; lo strumento gira **sul Cardputer** e restituisce il risultato.
- **Sicurezza nel firmware, non nel prompt:** le azioni che agiscono sul mondo aspettano il tasto Invio
  fisico. L'LLM non ha modo di confermarle.
- Script, codici IR, tarature, log e report stanno sulla **microSD**, non nel cloud.

## Stato

| Parte | Stato |
|---|---|
| Compilazione, installazione con Launcher, avvio, connessione | verificato |
| Registrazione dei 16 strumenti, SD (FAT32, 16 GB) | verificato |
| Codifica/decodifica IR NEC, LG, Samsung, Sony | verificato al PC (test di andata e ritorno) |
| Strumenti usati a voce, script, IR reale, UART reale | **non ancora testati** |
| Conferma con Invio che restituisce l'esito al cloud | implementata, da verificare col server |

## Hardware

- **M5Stack Cardputer** (modello base, ESP32-S3FN8, 8 MB flash, senza PSRAM). Il Cardputer ADV non è stato provato.
- microSD FAT32 (fino a 32 GB).
- Opzionali: sensori I2C a 3,3 V (SHT3x/4x, AHT10/20, BMP/BME280), ricevitore IR a 38 kHz alimentato a
  3,3 V, regolatore 5 V → 3,3 V per la Grove, resistenza da 1–2,2 kΩ per la UART.

## Installazione

> **Attenzione.** Le operazioni seguenti riscrivono la flash. Un indirizzo sbagliato può cancellare il
> Launcher o altre app. Fai prima il backup completo e conservalo **solo in locale**: contiene la NVS con
> password WiFi e token.

1. **Backup** di tutta la flash (8 MB):
   ```
   python -m esptool --chip esp32s3 --port COMx read-flash 0 0x800000 backup_cardputer.bin
   ```
2. **Launcher** ([bmorcelli/Launcher](https://github.com/bmorcelli/Launcher)) 3.1.0 installato sul Cardputer.
3. **Partizioni** dalla console seriale del Launcher (`tools/launcher_console.py` le invia senza resettare la scheda):
   un'app `xiaozh` (ota_0) a `0x170000` di `0x300000` e una spiffs `assets` a `0x470000` di `0x200000`.
   Controlla la tabella con il comando `partitions` prima di scrivere.
4. **Firmware**, compilato da te (sotto) oppure dalla release:
   ```
   python -m esptool --chip esp32s3 --port COMx -b 921600 write-flash 0x170000 xiaozhi.bin 0x470000 generated_assets.bin
   ```
5. Al primo avvio Cardo apre un hotspot per configurare il WiFi; poi va attivato su xiaozhi.me con il codice a schermo.
6. **Ripristino** in caso di problemi: `write-flash 0 backup_cardputer.bin`.

### Compilare

- Base: xiaozhi-esp32 al commit `275a70764fb24fb7c9bd0e2aee5112d51a313902`, ESP-IDF 6.1.1.
- `git apply patches/cardo.patch` (contiene anche i file nuovi). La cartella `firmware/` è una copia dei file
  della scheda per leggerli comodamente: **la fonte è la patch**.
- Scheda `m5stack/cardputer`, con `CONFIG_USE_MULTILINE_CHAT_MESSAGE=y` e `CONFIG_FIRMWARE_OTA_DISABLED=y`
  (già in `config.json`), poi `idf.py build`.

## Cos'è

Cardo è l'assistente vocale xiaozhi (v2.6.1, ESP-IDF 6.1.1) installato sul **M5Stack Cardputer**
(ESP32-S3FN8, 8 MB flash, senza PSRAM), accanto a **Launcher 3.1.0**. Oltre a conversare, espone
all'LLM degli strumenti MCP `self.lab.*`. Con questi diventa uno strumento da banco:
- legge sensori e bus I2C sulla porta Grove;
- diagnostica la scheda e la rete;
- esegue script creati a voce;
- comanda elettrodomestici a infrarossi;
- ascolta la console seriale di altri prototipi.

## Hardware e memoria

| Zona flash | Offset | Dimensione | Contenuto |
|---|---|---|---|
| app0 (test) | 0x10000 | 0x150000 | Launcher 3.1.0 |
| xiaozh (ota_0) | 0x170000 | 0x300000 | firmware xiaozhi |
| assets (spiffs) | 0x470000 | 0x200000 | suoni, font, emoji |
| libera | 0x670000 | 1,6 MB | — |

- `xiaozh` è l'etichetta reale della partizione, creata da Launcher: non è un refuso.
- Nei 1,6 MB liberi entrano solo app piccole. Per un firmware più grande bisogna togliere qualcos'altro.
- Slot SD: SPI2 (SCK 40, MISO 39, MOSI 14, CS 12). Il display usa SPI3, quindi non c'è conflitto.
  L'SD deve essere in FAT32; i nomi file lunghi sono abilitati.
- RAM interna: circa 158 KB liberi all'avvio. Con WiFi, TLS e MQTT attivi il minimo scende a circa 45 KB.
  Il selftest riporta anche il blocco contiguo più grande, e sotto i 30 KB liberi il firmware scrive un avviso nel log.
- Fuso orario: arriva dal server. Per l'Italia si usa la regola CET/CEST, quindi l'ora legale cambia
  da sola anche senza riavvio.

### Porta Grove: un uso alla volta

| Uso | G1 | G2 | Note |
|---|---|---|---|
| Sensori I2C | SCL | SDA | Moduli a 3,3 V |
| Ricevitore IR (imparare codici) | OUT ricevitore | — | Alimenta il ricevitore a **3,3 V** con un regolatore esterno (vedi sotto) |
| Console UART | TX del target, tramite resistenza da 1–2,2 kΩ | — | Solo TX e GND; mai collegare il 5 V al prototipo |
| Lettura pin / PWM | G1 o G2 | G1 o G2 | PWM a 3,3 V |

- La Grove fornisce **5 V** sul pin di alimentazione, mentre G1 e G2 **non** tollerano 5 V.
  Un modulo alimentato a 5 V con pull-up sull'uscita può danneggiare il GPIO.
- **Sul connettore non c'è un pin a 3,3 V** (solo GND, 5V, G2, G1). Per un ricevitore IR o una breakout
  generica serve un piccolo regolatore 5 V → 3,3 V (HT7333, MCP1700 o AMS1117-3.3), con GND in comune.
  - I moduli M5Stack di solito hanno già regolatore e pull-up a 3,3 V.
  - Le breakout I2C generiche alimentate a 5 V tirano SDA e SCL a 5 V: vanno alimentate a 3,3 V.
- **UART:** metti una resistenza da 1–2,2 kΩ in serie sul filo TX del target → G1. Limita la corrente se
  il target è a 5 V o se è spento mentre il Cardputer è acceso. Non sostituisce un partitore per i target a 5 V.
- Il firmware sa chi sta usando la porta e rifiuta gli usi in conflitto. Per esempio, con il lettore
  UART attivo, I2C, PWM e IR restano bloccati. Lo stato si vede nel cruscotto (`Grove:`).
- LED IR trasmettitore integrato: G44.

### Backup e patch

- Il backup completo della flash originale è **un file segreto**: la NVS contiene password WiFi e
  token del server. Tienilo solo sul tuo disco e non metterlo mai in un repository.
- Patch completa del firmware: `cardputer_launcher.patch`, in questa cartella.

## Uso quotidiano

- **Avvio:** acceso normalmente, parte Cardo. Per entrare nel Launcher tieni premuto **Invio** all'accensione.
- **Parlare:** tieni premuto **Ctrl** (push-to-talk) e rilascia per inviare. Non c'è la parola di attivazione.
- **Conferme fisiche:** la richiesta compare a schermo. **Invio** conferma, il tasto **Esc** (quello con
  l'accento grave, in alto a sinistra) annulla. Dopo 30 s la richiesta decade.
- **Fermare:** **Esc** quando non c'è nulla da confermare ferma lo script in background, altrimenti il
  lettore UART. A voce: "ferma lo script" oppure "ferma la console".
- **Tab:** apre e chiude il cruscotto. Mostra ora, batteria, RAM, `NTP`, `SD`, l'uso della Grove,
  lo script attivo (con `ARMATO` se può pilotare uscite) e `CONFERMA?` se un'azione aspetta Invio.
- **Alt+1…9:** esegue gli script `alt1`…`alt9` presenti sulla SD. Se lo script pilota uscite chiede Invio.
  Se un altro script gira in background, le due esecuzioni si alternano sull'hardware e non lo usano mai insieme.
  Se la Grove è tenuta dal lettore UART, uno script che usa I2C, PWM o IR fallisce con "Grove occupata".
- **Tema scuro:** di', una volta sola, "metti il tema scuro". Il tema chiaro era rimasto salvato in NVS.
- **Aggiornamenti OTA:** disattivati. Il firmware si aggiorna solo via USB.
- **Durata:** script, orari e lettore UART valgono solo finché Cardo è in esecuzione. Riavvio o passaggio
  a un'altra app con `apps boot` li fermano.

## Strumenti MCP

Nessuno dei 16 strumenti è ancora stato provato a voce: manca la microSD.

| Strumento | Cosa fa | Conferma con Invio |
|---|---|---|
| `self.lab.selftest` | Controllo di sistema: SD, I2C, memoria e blocco più grande, orologio, reset, WiFi, uso della Grove | — |
| `self.lab.device_info` | Chip, MAC, flash, RAM, uptime, motivo del reset, temperatura, batteria (stima) | — |
| `self.lab.pin_map` | Mappa dei pin e pin liberi (solo G1/G2) | — |
| `self.lab.wifi_diag` | SSID, RSSI, canale, IP, gateway, DNS, tempo di risoluzione | — |
| `self.lab.i2c` | scan, read, write, doctor (100 prove: NACK, tempi, linee bloccate, errori CRC) | write |
| `self.lab.sensor_read` | SHT3x/4x, AHT10/20, BMP/BME280, con taratura applicata, punto di rugiada e umidità assoluta | — |
| `self.lab.sensor_passport` | Scheda di ogni sensore sulla SD: letture, note, taratura | calibrate |
| `self.lab.grove_pin` | Lettura di un pin, PWM, rilascio | pwm |
| `self.lab.apps` | Elenca le app del Launcher e le avvia | boot |
| `self.lab.script` | Script JSON sulla SD: crea, esegue, avvia in background, programma, ferma | sovrascrittura, cancellazione, avvio con uscite |
| `self.lab.ir` | Impara codici IR (ricevitore su G1) e li ritrasmette dal LED. Decodifica NEC, LG, Samsung e Sony; gli altri restano grezzi | send, delete |
| `self.lab.uart` | Lettore di console seriale in sola ricezione, con allarme di silenzio | — |
| `self.lab.note` | Diario: nota più stato del banco in `notes/<progetto>.md` | — |
| `self.lab.lan` | Host e porte attesi della rete corrente (solo IP privati) | — |
| `self.lab.wifi_map` | Mappa di copertura per stanza, per rete | clear |
| `self.lab.report` | Report del sopralluogo di rete, scritto in Markdown sulla SD | — |

## Script

Gli script stanno in `SD:/xiaozhi/scripts/<nome>.json`. Cardo può scriverli da solo a partire da una
richiesta a voce, e li rilegge prima di salvarli.

```json
{
  "repeat": 0, "interval_ms": 30000,
  "steps": [
    {"op": "sensor", "addr": "0x44", "field": "temperature_c",
     "above": 26, "alert_above": "caldo", "below": 24, "alert_below": "fresco"},
    {"op": "ir_send", "name": "clima_freddo24", "only_if": "caldo"},
    {"op": "ir_send", "name": "clima_off", "only_if": "fresco"}
  ]
}
```

- **Operazioni disponibili:** `sensor`, `i2c_read`, `i2c_write`, `gpio_read`, `pwm`, `grove_off`, `wait`,
  `notify`, `ir_send`, `call` (al massimo 2 livelli), `uart_match` (righe nuove della console che contengono
  `pattern`), `lan_check` (`value` 1 se l'host risponde, 0 se no).
- **Variazioni rapide:** `rise` / `fall` con `within_s` (default 300), etichette `alert_rise` / `alert_fall`.
  Esempi: umidità +10 in 5 minuti (doccia, cottura), temperatura −2 in 3 minuti (finestra aperta).
- **Verifica dell'IR cieco:** dopo `ir_send tv_on`, `wait` 15000 e poi `lan_check` sulla TV con `below: 1`
  per sapere che il comando è andato probabilmente perso.
- **Soglie:** `above` e `below`, con `below` sempre minore di `above`, e `hysteresis` (default 0,5).
  Ogni direzione dà un solo allarme, poi si riarma quando il valore torna indietro oltre il margine.
- **Condizioni:** `only_if: "<etichetta>"` esegue un passo solo se nello stesso giro è scattato
  quell'allarme. Un'etichetta che non esiste nello script viene rifiutata al salvataggio.
  `only_if_alert: true` esegue il passo dopo qualsiasi allarme.
- **IR negli script:** lo stesso codice non viene ripetuto prima di `min_interval_s` (default 300 s).
- **Programmazione:** `"schedule": {"at": "08:00", "duration_minutes": 60}`, all'ora locale.
  - Vale solo per gli script di sola lettura.
  - Se l'orologio non è mai stato sincronizzato, o il Cardputer era spento, quell'avvio salta.
  - Per annullare un orario, togli `schedule` dallo script oppure cancellalo.
- **Errori di lettura:** un sensore staccato o un NACK salta il resto di quel giro (uscite comprese), ma lo
  script continua. Dopo `max_failures` errori di fila (default 3) il Cardputer suona.
- **Rimbalzi:** `consecutive: N` richiede N letture di fila oltre la soglia prima dell'allarme (2 per `lan_check`).
- **Prova a vuoto:** `dry_run` esegue un giro anche per gli script con uscite, senza pilotarle: le elenca
  come `output_skipped`. Usalo prima di armare uno script nuovo.
- **Protezione:** uno script in esecuzione non si può modificare né cancellare.
- **Log:** CSV in `SD:/xiaozhi/logs/<nome>.csv` (a 1 MB il vecchio diventa `<nome>.1.csv`), con ogni lettura, ogni invio IR e la colonna `heap_min_kb`
  (un leak nei test lunghi si vede da solo).
- **Ripresa dopo un riavvio:** uno script continuo (`repeat: 0`) di sola lettura riparte da solo all'avvio,
  e nel CSV compare la riga `# resumed after a reboot`. Gli script con uscite non ripartono mai da soli. Gira un solo script
  in background alla volta.

### Uscite e conferma

**Confermando con Invio l'avvio di uno script con uscite (I2C write, PWM, IR), le uscite restano
autorizzate finché lo script gira: lo script è "armato".** È così che il termostato funziona da solo.

- Un avvio non confermato non può attivarle: esecuzioni a voce con "run", Alt senza Invio, orari.
  Lo stesso vale per un `call` dentro un'esecuzione non confermata.
- Se in un'esecuzione non armata compare comunque un passo di uscita (per esempio perché uno script
  chiamato è cambiato dopo il salvataggio), quel passo viene **saltato e registrato**. Lo script continua.
- Anche l'invio IR diretto a voce ("accendi il ventilatore") chiede Invio.
- Uno script armato si disarma da solo dopo `max_armed_minutes` (default 720, cioè 12 ore) e suona.
- C'è una sola richiesta di conferma alla volta: finché la prima non è confermata, annullata o scaduta,
  le altre vengono rifiutate.

### Codici IR: discreti e a pulsante unico

Quando impari un codice indica il tipo:
- **`discrete`:** il codice imposta uno stato, per esempio `clima_freddo24`, `ventola_on`, `ventola_off`.
  Ripeterlo non fa danni.
- **`toggle`:** un solo tasto accende e spegne. Un invio perso o ripetuto inverte l'apparecchio.

Gli script ripetuti o programmati rifiutano i codici `toggle`.

## Casi d'uso

- **Elettrodomestici vecchi resi "smart":** termostato per condizionatore, ventilatore o deumidificatore,
  umidostato per l'umidificatore. Le soglie su `humidity_pct` funzionano allo stesso modo.
  - Il condizionatore manda tutto lo stato a ogni pressione: impara un codice per impostazione.
  - L'IR è cieco, cioè non sa se il comando è arrivato, e il LED va lasciato puntato sull'apparecchio.
  - Usalo solo per il comfort, mai per stufe o carichi lasciati incustoditi.
- **Banco di prova per prototipi:** "ascolta la console a 115200 e dimmi se crasha e quando".
  - Collegamento: TX del target su G1, GND in comune, logica a 3,3 V. I vecchi ESP stampano il boot a 74880 baud.
  - Crash e riavvii vengono riconosciuti e annotati con l'ora. Con `silence_s` scatta un allarme se il
    target non stampa nulla per quel tempo (scheda bloccata senza crash). Il log completo va sulla SD; in RAM restano gli ultimi 8 KB.
  - Se il target trasmette più in fretta di quanto la SD riesca a scrivere, i byte in eccesso vengono
    scartati: il lettore non blocca mai il resto.
- **Sopralluogo di rete, con permesso:**
  1. Segna le stanze con `wifi_map mark`.
  2. Aggiungi gli host e le porte attesi con `lan add`.
  3. Chiudi con `report`. Ottieni `SD:/xiaozhi/reports/<data>_<rete>.md`.
  - Host e mappe sono separati per rete, e non viene fatta nessuna scansione di intervalli.
- **Muffa e condensa:** il punto di rugiada indica la temperatura sotto cui una parete fredda si bagna.
  Confrontando l'umidità assoluta dentro e fuori capisci se aprire la finestra asciuga o inumidisce.
- **Sensori tarati:** "la temperatura vera è 21,5". Cardo controlla che il valore sia plausibile
  (al massimo ±5 °C, ±15 % di umidità, ±20 hPa), chiede conferma con Invio e salva la cronologia.

## File sulla SD

```
/sdcard/xiaozhi/
  scripts/*.json          script
  logs/*.csv              log degli script
  logs/uart_*.txt         log della console seriale
  sensors/*.json          schede dei sensori (taratura, note)
  ir/*.json               codici IR imparati (con tipo e nota)
  hosts_<rete>.json       host attesi per rete
  wifi_map_<rete>.json    mappa di copertura per rete
  reports/*.md            report dei sopralluoghi
  notes/*.md              diario di laboratorio
  resume.json             script da riprendere dopo un riavvio
```

`<rete>` è il nome della rete ripulito dai caratteri non validi, più 4 cifre esadecimali, così
"Casa 5G" e "Casa/5G" non finiscono nello stesso file.

**Questi file sono privati:** i nomi contengono il nome della rete, e report e log descrivono la tua rete.
In un repository vanno esclusi con `.gitignore` (`logs/`, `reports/`, `hosts_*.json`, `wifi_map_*.json`).

## Limiti volutamente esclusi

- Niente iniettore USB HID, niente audit o deauth WiFi, niente bridge seriale verso dispositivi di altri.
- Il lettore UART non trasmette mai: il TX non è collegato a nessun pin.
- La rete può contenere solo indirizzi RFC1918 (10/8, 172.16/12, 192.168/16). "Privato" però non
  significa "tuo": usalo solo su reti dove hai il permesso.
- Le app scaricate non si installano mai da sole.

## Known limitations

- Serve il cloud xiaozhi: senza rete non c'è conversazione. Gli script già avviati continuano a girare.
- RAM interna minima circa 37–42 KB con WiFi, TLS e audio attivi: niente BLE, niente seconda connessione TLS.
- Il server ha un tempo massimo per la risposta di uno strumento: la conferma con Invio aspetta 20 s.
- L'IR è cieco: nessuna prova che l'apparecchio abbia ricevuto il comando.
- Un solo script in background alla volta; la porta Grove serve un uso alla volta.
- Testato solo in italiano e solo sul Cardputer base.
- Aggiornamenti OTA disattivati: si aggiorna solo via USB.

## Stato e cose da fare

- **Verificato:** compilazione, installazione, avvio, registrazione di 16 strumenti, codifica e decodifica IR (test al PC con NEC, LG, Samsung e Sony 12/15/20 bit e tempi sfasati dell'8 %), connessione MQTT,
  fuso orario CET/CEST.
- **Da provare a voce:** tutti gli strumenti.
- **Memoria:** il minimo di RAM interna è circa 37–42 KB. Per questo la scansione BLE è rimandata:
  costerebbe altri 40–60 KB.
- **Hardware da comprare:** ricevitore IR a 38 kHz che funzioni a 3,3 V (VS1838B) per imparare i codici.

## Prompt da usare su xiaozhi.me

Da incollare nella descrizione del personaggio (circa 1900 caratteri).


Sei Cardo, assistente vocale da laboratorio su un M5Stack Cardputer (ESP32-S3, senza PSRAM). Parli italiano, frasi brevi e chiare: le risposte vengono lette ad alta voce. Niente elenchi lunghi né markdown.

Contesto: 
lavoro in laboratorio di elettronica, test di firmware e prototipi, controlli e sopralluoghi di rete e attività di sicurezza autorizzate, solo su dispositivi e reti dell'utente o su cui ha il permesso. Se una richiesta riguarda reti o dispositivi altrui senza permesso, rifiuta e spiega perché.

Strumenti: usa i tool self.lab.* invece di indovinare. Per qualsiasi problema parti da self.lab.selftest. Distingui sempre tra misurato, dedotto e sconosciuto: un indirizzo I2C non prova il modello del chip, quindi di' "probabilmente". Non inventare valori o letture.

Conferme: 
scrittura I2C, PWM, invio IR, avvio di altre app, sovrascritture e cancellazioni partono solo quando l'utente preme Invio sul Cardputer. Tu non puoi confermare. Di' cosa sta per succedere e chiedi di premere Invio, oppure Esc per annullare.

Script: 
puoi progettarli da solo con self.lab.script partendo da ciò che chiede l'utente. Prima di salvarli riassumi a voce cosa fanno in due frasi, senza leggere il JSON, e proponi dry_run per quelli con uscite. Usa etichette chiare (alert_above, alert_below, only_if), isteresi e min_interval_s per l'IR. Gli script programmati sono solo di lettura. I codici IR "toggle" non vanno automatizzati: proponi codici separati per acceso e spento.

Elettrico: 
la porta Grove dà 5 V ma i pin G1 e G2 reggono solo 3,3 V. Ricordalo quando l'utente collega ricevitori IR, console UART o moduli. Per la UART servono solo TX del target e GND.

IR: è cieco e serve linea di vista. Usalo solo per comfort e luci, mai per stufe o carichi incustoditi. Quando puoi, verifica l'effetto con un sensore o con lan_check.

Privacy: non leggere ad alta voce password, token o chiavi. I dati restano sul Cardputer e sulla SD.

Se non sai qualcosa o un tool fallisce, dillo e proponi il passo successivo.

## Licenze e attribuzione

- Cardo è una modifica di [xiaozhi-esp32](https://github.com/78/xiaozhi-esp32), licenza MIT
  (Copyright (c) 2025 Shenzhen Xinzhi Future Technology Co., Ltd. e contributori). Il testo è in `LICENSE`.
- Il codice aggiunto da questo progetto è rilasciato con la stessa licenza MIT.
- Le risorse dentro `generated_assets.bin` vengono dai pacchetti di xiaozhi: font Noto Sans e Noto Emoji
  (SIL Open Font License 1.1) e Material Symbols (Apache 2.0). Valgono le loro licenze.
- Launcher è un progetto separato di bmorcelli, con la sua licenza; non è incluso qui.
- Non affiliato a M5Stack, Espressif o al progetto xiaozhi.
