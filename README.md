# XiaoWifiSense

Rilevamento di movimento e presenza tramite Wi-Fi CSI su Seeed XIAO ESP32S3, senza sensori.

## Uso
- Secrets del repo: `WIFI_SSID`, `WIFI_PASS` (rete a 2,4 GHz). Il repo deve restare privato.
- GitHub Actions pubblica `wifisense-merged.bin` nella release `firmware-latest`: va flashato all'indirizzo `0x0`.
- Collega l'antenna esterna alla presa U.FL.
- Al primo avvio la calibrazione dura 20 s, a stanza vuota (il LED lampeggia).
- Per ricalibrare: tieni premuto il tasto B per 1 s, oppure usa il pulsante nella pagina web.
- Pagina web: `http://wifisense.local` oppure l'IP che vedi nel router.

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
      - name: "WiFi Sense score"
        value_template: "{{ value_json.score }}"
```
