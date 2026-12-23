# Estufa de filamentos

Painel web da estufa caseira de secagem de filamentos (PLA, PETG, ABS), controlada por um ESP32.

- **Painel:** https://nattanlima.github.io/estufa-filamentos/
- O painel lê o estado da estufa no Supabase e envia comandos mediante PIN.
- A pasta `firmware/` guarda os arquivos `.bin` para atualização pela nuvem (OTA):
  exporte na Arduino IDE em *Sketch > Exportar binário compilado*, suba aqui o arquivo
  `estufa_filamentos.ino.bin` e informe a URL no painel (Avançado > Atualizar firmware).
