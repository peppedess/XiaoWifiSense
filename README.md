# XiaoWifiSense

Rilevamento di movimento e presenza tramite Wi-Fi CSI su Seeed XIAO ESP32S3, senza sensori.

## Installazione
Apri **https://peppedess.github.io/XiaoWifiSense/** in Chrome, collega lo XIAO via USB-C e premi **Installa**.
A fine scrittura la pagina chiede la rete Wi-Fi (2,4 GHz) e la invia alla scheda tramite Improv Serial:
il firmware non contiene password e le credenziali restano solo nella flash della scheda.

Ogni push su `main` ricompila, aggiorna la pagina (branch `gh-pages`) e la release `firmware-latest`.

## Uso
- LED lento: Wi-Fi da configurare. LED veloce: calibrazione (stanza vuota per 20 s). LED acceso: movimento.
- Per ricalibrare: tieni premuto il tasto B per 1 s, oppure usa il pulsante nella pagina della scheda.
- Pagina della scheda: `http://wifisense.local` oppure l'IP che vedi nel router.
- Collega l'antenna esterna alla presa U.FL.

## Addestramento
Dalla pagina della scheda, sezione Addestramento:
1. Registra almeno 60 s per ciascuna classe: Vuoto (esci dalla stanza), Movimento (cammina), Fermo (seduto o in piedi immobile). Meglio più registrazioni in punti diversi.
2. Premi Addestra il modello: la rete (21 feature, 16 neuroni, 3 classi) si allena nel browser e mostra la precisione su dati mai visti.
3. Premi Invia alla scheda: il modello viene salvato nella flash e usato subito.

I dati registrati restano in RAM fino al riavvio (massimo 15 minuti); Esporta CSV li salva sul telefono.

## Home Assistant (configuration.yaml)
```yaml
rest:
  - resource: http://IP_DELLO_XIAO/api/state
    scan_interval: 2
    binary_sensor:
      - name: "Movimento WiFi"
        device_class: motion
        value_template: "{{ value_json.motion }}"
      - name: "Presenza WiFi"
        device_class: occupancy
        value_template: "{{ value_json.presence }}"
    sensor:
      - name: "WiFi Sense stato"
        value_template: "{{ value_json.label if value_json.model else ('Movimento' if value_json.motion else 'Vuoto') }}"
      - name: "WiFi Sense score"
        value_template: "{{ value_json.score }}"
```
