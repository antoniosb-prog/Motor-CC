# Controle de Ventoinha em Tempo Real — Arduino + Dash

Projeto com dois componentes:

```
fan_control/
├── arduino/
│   └── fan_control.ino     # Sketch do Arduino (PWM + leitura de RPM)
└── dash_app/
    ├── app.py               # Dashboard web (Dash/Plotly) com gráfico e controles
    └── requirements.txt      # Dependências Python
```

## 1. Hardware necessário
- Arduino (Uno, Nano, ou similar)
- Ventoinha de 12V com fio de tacômetro (3 ou 4 pinos: +12V, GND, tacômetro, [PWM])
- MOSFET canal N (ex: IRLZ44N) ou módulo driver para chavear a corrente da ventoinha
- Resistor de pull-up de 10kΩ no fio de tacômetro (se necessário)
- Fonte externa de 12V para a ventoinha

## 2. Ligações
| Componente          | Pino Arduino |
|----------------------|--------------|
| Gate do MOSFET (PWM) | Pino 9       |
| Fio do tacômetro     | Pino 2 (INT0)|
| GND comum            | GND          |

> Os GNDs do Arduino, da fonte 12V e da ventoinha **devem estar interligados**.

## 3. Gravando o Arduino
1. Abra `arduino/fan_control.ino` na IDE do Arduino.
2. Selecione a placa e a porta corretas.
3. Faça o upload do sketch.
4. Anote o nome da porta serial (ex: `COM3`, `/dev/ttyUSB0`, `/dev/ttyACM0`) — você vai precisar dela no próximo passo.

## 4. Rodando o Dashboard
```bash
cd dash_app
pip install -r requirements.txt
```

Edite a linha abaixo em `app.py` com a porta correta do seu Arduino:
```python
SERIAL_PORT = "COM3"   # ajuste para a sua porta
```

Depois execute:
```bash
python app.py
```

Abra o navegador em **http://127.0.0.1:8050**.

## 5. Como funciona
- O Arduino envia periodicamente `RPM:<valor>` pela serial — o Dash lê isso em uma
  thread separada e alimenta um gráfico de linha em tempo real (atualizado a cada 1s).
- O painel web tem:
  - **Slider** de 0–100% para ajuste fino da velocidade angular (duty cycle PWM).
  - **Botões de preset** (0%, 25%, 50%, 75%, 100%).
  - **Botões +10% / -10% / Parar** para ajuste incremental rápido.
- Cada mudança de velocidade envia `S:<0-255>` pela serial para o Arduino, que aplica
  o novo valor de PWM na ventoinha via `analogWrite`.
- O indicador de status no topo mostra se a conexão serial está ativa, e o app tenta
  reconectar automaticamente se a conexão cair.

## 6. Possíveis extensões
- Controle em malha fechada (PID) usando o RPM lido para atingir um alvo de RPM exato,
  em vez de apenas duty cycle.
- Registro histórico (CSV/banco de dados) dos dados de RPM.
- Autenticação/múltiplos usuários se o dashboard for exposto na rede.
