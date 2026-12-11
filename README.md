# Robo Vision Tracker — Visão Computacional & Telemetria 4WD

Sistema em **Python** desenvolvido por **Gerson Aguiar (GG)** para navegação assistida por visão computacional em veículos robóticos **4WD** (aplicado às demonstrações da **LIMIAR** e do laboratório **ECOSHUB**).

## Funcionalidades Principais
- **Seguidor de Linha em Tempo Real**: Processamento de região de interesse (ROI) com limiarização inversa e cálculo de centroide via momentos geométricos (`cv2.moments`).
- **Rastreamento de Objetos por Cor (HSV)**: Segmentação morfológica com filtro de ruído para seguir alvos coloridos (Verde, Laranja ou Azul).
- **Leitura de Marcadores ArUco (`DICT_4X4_50`)**: Identificação de tags fiduciais e cálculo do ângulo de desvio em graus.
- **Comunicação Serial com Arduino (`pyserial`)**: Envio automático dos comandos de direção (`F`, `L`, `R`, `S`) para Ponte H L298N / L293D.
- **Painel Web de Telemetria (Flask)**: Streaming MJPEG ao vivo, troca dinâmica de modo e modo de simulação automático caso nenhuma webcam esteja conectada.

## Estrutura do Projeto
- `app.py`: Servidor Flask e rotas REST/MJPEG da interface de telemetria.
- `vision_tracker.py`: Pipeline OpenCV, NumPy e controlador serial.
- `arduino/robo_4wd_serial.ino`: Sketch pronto para gravar no Arduino Uno/Nano.
- `templates/index.html` e `static/style.css`: Painel web responsivo.

## Como Executar

1. **Instale as dependências Python:**
   ```bash
   pip install -r requirements.txt
   ```

2. **Inicie o servidor de visão e telemetria:**
   ```bash
   python app.py
   ```

3. **Acesse o painel no navegador:**
   Abra `http://localhost:5000` (funciona tanto com webcam real quanto no modo simulado automático).

## Exporta��o de Dados
- `GET /api/export/csv`: Baixa o snapshot atual da telemetria do rob� 4WD em formato CSV.

