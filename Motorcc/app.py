"""
============================================================
Dashboard de Controle de Ventoinha (Arduino + Dash)
------------------------------------------------------------
- Conecta com o Arduino via porta serial
- Lê o RPM enviado pelo Arduino em uma thread separada
- Aplica um filtro EMA (Exponential Moving Average) no RPM recebido,
  para suavizar ruídos de leitura
- Exibe um gráfico em tempo real (RPM x tempo relativo, desde o início),
  ocupando a largura da tela, com linha contínua suavizada (spline)
- Dois modos de controle, selecionáveis por abas na própria página:
    • MALHA ABERTA  -> o app define o duty cycle (PWM) diretamente,
                       via slider / botões de degrau, numa sidebar.
    • MALHA FECHADA -> o app define uma referência de velocidade (RPM)
                       e um controlador PID (rodando aqui no Python)
                       ajusta o PWM automaticamente para perseguir essa
                       referência. Também dá pra usar referências
                       predefinidas em onda senoidal ou quadrada.
- Botão de liga/desliga digital (sem relé) em destaque, presente em
  ambos os modos: força PWM = 0 sem parar a leitura de RPM.
- Reconecta automaticamente à porta serial em caso de queda

Como rodar:
    pip install -r requirements.txt
    python app.py
Depois abra http://127.0.0.1:8050 no navegador.

IMPORTANTE: ajuste a variável SERIAL_PORT abaixo para a porta
onde o Arduino está conectado (ex: "COM3" no Windows,
"/dev/ttyUSB0" ou "/dev/ttyACM0" no Linux/Mac).
============================================================
"""

import json
import math
import re
import threading
import time
from collections import deque

import dash
import serial
from dash import Input, Output, State, dcc, html
import plotly.graph_objs as go

# ------------------------------------------------------------------
# CONFIGURAÇÕES
# ------------------------------------------------------------------
SERIAL_PORT = "COM4"        # <-- AJUSTE AQUI a porta do Arduino
BAUD_RATE = 9600

MAX_POINTS = 220             # janela do gráfico (a sidebar de controle
                              # ocupa parte da largura, então mantemos
                              # uma janela compacta o bastante pra caber
                              # bem ao lado dela)

UPDATE_INTERVAL_MS = 100     # frequência de atualização do gráfico (fluido)
CONTROL_INTERVAL_S = 0.1     # período do laço de controle
RECONNECT_DELAY_S = 2        # intervalo entre tentativas de reconexão
EMA_ALPHA = 0.25             # fator de suavização do filtro EMA (0 < alpha <= 1)

PWM_PRESETS = [0, 25, 50, 75, 100]     # % de duty cycle (malha aberta)

REF_RPM_MAX = 1500           # <-- AJUSTE conforme o RPM máximo real do motor
RPM_PRESETS = [0, 25, 50, 75, 100]     # % de REF_RPM_MAX (malha fechada)

WAVEFORM_PERIOD_S = 8.0     # período das ondas senoidal/quadrada (malha fechada)

# Ganhos do PID de malha fechada (velocidade -> PWM). Valores conservadores;
# ajuste conforme a resposta real do motor/ventoinha.
PID_KP = 1
PID_KI = 0.0
PID_KD = 0.0

MODE_OPEN = "open_loop"
MODE_CLOSED = "closed_loop"

RPM_PATTERN = re.compile(r"RPM:(-?\d+)")

# ------------------------------------------------------------------
# ESTADO COMPARTILHADO (thread de leitura serial / laço de controle <-> Dash)
# ------------------------------------------------------------------
data_lock = threading.Lock()
timestamps = deque(maxlen=MAX_POINTS)
rpm_values = deque(maxlen=MAX_POINTS)   # valores já suavizados (EMA)
reference_values = deque(maxlen=MAX_POINTS)  # referência de RPM (malha fechada)

last_rpm = {"value": 0.0}
current_pwm = {"value": 0}
connection_status = {"connected": False, "message": "Não conectado"}
ema_state = {"value": None}                    # estado interno do filtro EMA

app_start_time = time.time()                   # referência para o tempo relativo (t=0)

# Estado de controle compartilhado entre a interface e o laço de controle
control_state = {
    "mode": MODE_OPEN,
    "power": True,
    "target_pwm_pct": 0,        # alvo em % (malha aberta)
    "target_rpm_pct": 0,        # alvo em % de REF_RPM_MAX (malha fechada)
    "waveform": None,           # None | "sine" | "square" (malha fechada)
    "waveform_start": 0.0,
}

pid_state = {"integral": 0.0, "last_error": 0.0, "last_time": None}

ser = None


# ------------------------------------------------------------------
# COMUNICAÇÃO SERIAL
# ------------------------------------------------------------------
def connect_serial():
    """Tenta abrir a conexão serial com o Arduino."""
    global ser
    try:
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1)
        time.sleep(2)  # tempo para o Arduino reiniciar após abrir a porta
        connection_status["connected"] = True
        connection_status["message"] = f"Conectado em {SERIAL_PORT}"
        ema_state["value"] = None  # reinicia o filtro após reconexão
        send_power(control_state["power"])
    except Exception as exc:
        connection_status["connected"] = False
        connection_status["message"] = f"Falha ao conectar: {exc}"


def apply_ema(new_value: float) -> float:
    """Aplica o filtro de média móvel exponencial (EMA) ao valor de RPM."""
    if ema_state["value"] is None:
        ema_state["value"] = new_value
    else:
        ema_state["value"] = EMA_ALPHA * new_value + (1 - EMA_ALPHA) * ema_state["value"]
    return ema_state["value"]


def read_serial_line() -> str:
    """Lê e decodifica uma linha da porta serial."""
    raw = ser.readline()
    return raw.decode("utf-8", errors="ignore").strip()


def handle_serial_line(line: str):
    """Processa uma linha de RPM recebida do Arduino e atualiza os buffers."""
    match = RPM_PATTERN.match(line)
    if not match:
        return

    raw_rpm = int(match.group(1))
    smoothed_rpm = apply_ema(raw_rpm)
    last_rpm["value"] = smoothed_rpm
    now = time.time()
    elapsed = round(now - app_start_time, 2)
    with data_lock:
        timestamps.append(elapsed)
        rpm_values.append(round(smoothed_rpm, 2))
        reference_values.append(round(current_reference_rpm(now), 2))


def serial_reader_thread():
    """Thread que fica lendo continuamente o RPM enviado pelo Arduino,
    reconectando automaticamente sempre que a conexão cair."""
    while True:
        if ser is not None and connection_status["connected"]:
            try:
                line = read_serial_line()
                if line:
                    handle_serial_line(line)
            except Exception:
                connection_status["connected"] = False
                connection_status["message"] = "Conexão perdida. Tentando reconectar..."
                time.sleep(RECONNECT_DELAY_S)
                connect_serial()
        else:
            time.sleep(RECONNECT_DELAY_S)
            connect_serial()


def send_pwm(value: int):
    """Envia o valor de PWM (0-255) para o Arduino."""
    value = max(0, min(255, int(value)))
    current_pwm["value"] = value
    if ser is not None and connection_status["connected"]:
        try:
            ser.write(f"S:{value}\n".encode("utf-8"))
        except Exception:
            connection_status["connected"] = False
            connection_status["message"] = "Erro ao enviar comando."


def send_power(power_on: bool):
    """Liga/desliga digitalmente (sem relé): o Arduino força PWM = 0
    quando desligado, mantendo a leitura de RPM ativa."""
    if ser is not None and connection_status["connected"]:
        try:
            ser.write(f"P:{1 if power_on else 0}\n".encode("utf-8"))
        except Exception:
            connection_status["connected"] = False
            connection_status["message"] = "Erro ao enviar comando."


# ------------------------------------------------------------------
# LAÇO DE CONTROLE (malha aberta / malha fechada)
# ------------------------------------------------------------------
def current_reference_rpm(now: float) -> float:
    """Calcula a referência de velocidade (RPM) no instante atual,
    considerando se há uma forma de onda (senoide/quadrada) ativa.
    Fora da malha fechada, a referência não é usada para controle, mas
    ainda é calculada para poder ser exibida como linha tracejada."""
    base_target = control_state["target_rpm_pct"] / 100.0 * REF_RPM_MAX
    waveform = control_state["waveform"]

    if waveform is None:
        return base_target

    t = now - control_state["waveform_start"]
    phase = (t % WAVEFORM_PERIOD_S) / WAVEFORM_PERIOD_S  # 0..1

    if waveform == "sine":
        return REF_RPM_MAX * (0.5 - 0.5 * math.cos(2 * math.pi * phase))
    if waveform == "square":
        return REF_RPM_MAX if phase < 0.5 else 0.0

    return base_target


def pid_step(reference_rpm: float, measured_rpm: float, now: float) -> int:
    """Um passo de um controlador PID simples (com anti-windup básico)
    que converte o erro de velocidade (RPM) em um duty cycle (0-255)."""
    last_time = pid_state["last_time"]
    dt = (now - last_time) if last_time is not None else CONTROL_INTERVAL_S
    dt = max(dt, 1e-3)

    error = reference_rpm - measured_rpm

    pid_state["integral"] += error * dt
    derivative = (error - pid_state["last_error"]) / dt

    output = (
        PID_KP * error
        + PID_KI * pid_state["integral"]
        + PID_KD * derivative
    )

    pwm = int(round(output))

    if pwm > 255 or pwm < 0:
        pid_state["integral"] -= error * dt

    pwm = max(0, min(255, pwm))

    pid_state["last_error"] = error
    pid_state["last_time"] = now

    return pwm


def reset_pid():
    pid_state["integral"] = 0.0
    pid_state["last_error"] = 0.0
    pid_state["last_time"] = None


def control_loop_thread():
    """Thread que, em malha aberta, mantém o PWM alinhado ao alvo definido
    na interface, e em malha fechada roda o PID perseguindo a referência
    de RPM (fixa ou em forma de onda)."""
    while True:
        time.sleep(CONTROL_INTERVAL_S)

        mode = control_state["mode"]
        power_on = control_state["power"]

        if not power_on:
            send_pwm(0)
            reset_pid()
            continue

        if mode == MODE_OPEN:
            pwm = int(round(control_state["target_pwm_pct"] * 255 / 100))
            send_pwm(pwm)
        elif mode == MODE_CLOSED:
            now = time.time()
            reference_rpm = current_reference_rpm(now)
            pwm = pid_step(reference_rpm, last_rpm["value"], now)
            send_pwm(pwm)


# ------------------------------------------------------------------
# INICIALIZAÇÃO
# ------------------------------------------------------------------
connect_serial()
reader_thread = threading.Thread(target=serial_reader_thread, daemon=True)
reader_thread.start()
control_thread = threading.Thread(target=control_loop_thread, daemon=True)
control_thread.start()

# ------------------------------------------------------------------
# APP DASH
# ------------------------------------------------------------------
app = dash.Dash(__name__)
app.title = "Controle de Ventoinha - Arduino"
app.config.suppress_callback_exceptions = True  # painéis mudam conforme o modo

app.index_string = """<!DOCTYPE html>
<html>
    <head>
        {%metas%}
        <title>{%title%}</title>
        {%favicon%}
        {%css%}
        <link rel="preconnect" href="https://fonts.googleapis.com">
        <link href="https://fonts.googleapis.com/css2?family=Space+Grotesk:wght@500;600;700&family=Inter:wght@400;500;600&family=JetBrains+Mono:wght@500;600&display=swap" rel="stylesheet">
        <style>
            html, body { margin: 0; background-color: #10141B; }
            ::-webkit-scrollbar { width: 10px; height: 10px; }
            ::-webkit-scrollbar-track { background: #10141B; }
            ::-webkit-scrollbar-thumb { background: #2A303C; border-radius: 6px; }
            .rc-slider-track { background-color: var(--accent, #FFB020) !important; }
            .rc-slider-handle { border-color: var(--accent, #FFB020) !important; }
            .rc-slider-handle:hover { border-color: var(--accent, #FFB020) !important; }
            .rc-slider-dot-active { border-color: var(--accent, #FFB020) !important; }
            .rc-slider-tooltip-inner {
                color: #4C9AFF !important;
                background-color: #F1F3F6 !important;
                border: none !important;
                box-shadow: none !important;
                font-weight: 600 !important;
            }
            .rc-slider-tooltip-arrow { border-top-color: #F1F3F6 !important; }
        </style>
    </head>
    <body>
        {%app_entry%}
        <footer>
            {%config%}
            {%scripts%}
            {%renderer%}
        </footer>
    </body>
</html>"""

# ------------------------------------------------------------------
# TOKENS DE DESIGN — tema "bancada de instrumentação": grafite escuro,
# leitura em âmbar de fósforo (como um osciloscópio analógico), com
# azul-aço para malha aberta e violeta para malha fechada, distinguindo
# os dois modos de controle à primeira vista.
# ------------------------------------------------------------------
COLORS = {
    "bg": "#10141B",             # grafite quase-preto, base do painel
    "panel": "#181D26",          # painéis, ligeiramente mais claros
    "panel_alt": "#1E2430",      # cartões internos da sidebar
    "border": "#2A303C",
    "text": "#EDEFF2",
    "text_muted": "#8791A3",
    "accent": "#FFB020",         # âmbar de fósforo — cor do traço do gráfico
    "accent_soft": "#3A2E14",    # fundo suave para destaques em âmbar
    "open": "#4C9AFF",           # azul-aço — identidade da malha aberta
    "closed": "#B983FF",         # violeta — identidade da malha fechada
    "danger": "#F2545B",
    "success": "#3ECF8E",
    "grid": "#232A35",
}

FONT_DISPLAY = "'Space Grotesk', 'Segoe UI', sans-serif"
FONT_BODY = "'Inter', 'Segoe UI', sans-serif"
FONT_MONO = "'JetBrains Mono', 'Consolas', monospace"

MODE_COLORS = {MODE_OPEN: COLORS["open"], MODE_CLOSED: COLORS["closed"]}
MODE_LABELS = {MODE_OPEN: "Malha Aberta", MODE_CLOSED: "Malha Fechada"}


def button_style(color: str = COLORS["open"], extra: dict | None = None) -> dict:
    style = {
        "backgroundColor": color,
        "color": "#0B0D12",
        "border": "none",
        "borderRadius": "8px",
        "padding": "10px 18px",
        "cursor": "pointer",
        "fontSize": "14px",
        "fontWeight": "600",
        "fontFamily": FONT_BODY,
    }
    if extra:
        style.update(extra)
    return style


def panel_style(extra: dict | None = None) -> dict:
    style = {
        "backgroundColor": COLORS["panel"],
        "border": f"1px solid {COLORS['border']}",
        "borderRadius": "16px",
        "padding": "20px",
    }
    if extra:
        style.update(extra)
    return style


def readout_style(accent: str, extra: dict | None = None) -> dict:
    """Estilo tipo 'display de instrumento' para os números de leitura:
    monoespaçado, com leve recuo e um brilho sutil na cor do modo ativo."""
    style = {
        "fontFamily": FONT_MONO,
        "fontSize": "20px",
        "fontWeight": "600",
        "color": accent,
        "backgroundColor": COLORS["panel_alt"],
        "border": f"1px solid {COLORS['border']}",
        "borderRadius": "10px",
        "padding": "10px 14px",
        "display": "inline-block",
        "letterSpacing": "0.5px",
        "boxShadow": f"inset 0 0 12px {accent}22",
    }
    if extra:
        style.update(extra)
    return style


def tab_style(active: bool, color: str) -> dict:
    return {
        "backgroundColor": color if active else "transparent",
        "color": "#0B0D12" if active else COLORS["text_muted"],
        "border": f"1px solid {color if active else COLORS['border']}",
        "borderRadius": "10px",
        "padding": "12px 26px",
        "cursor": "pointer",
        "fontSize": "15px",
        "fontWeight": "600",
        "fontFamily": FONT_DISPLAY,
        "transition": "all 0.15s ease",
    }


# ------------------------------------------------------------------
# BOTÃO DE LIGA/DESLIGA (destaque, presente em ambos os modos)
# ------------------------------------------------------------------
def build_power_button() -> html.Button:
    is_on = control_state["power"]
    glow = COLORS["success"] if is_on else COLORS["danger"]
    return html.Button(
        "⏻ LIGADO" if is_on else "⏻ DESLIGADO",
        id="power-btn",
        n_clicks=0,
        style={
            "backgroundColor": "#0B0D12",
            "color": glow,
            "border": f"2px solid {glow}",
            "borderRadius": "12px",
            "padding": "14px 30px",
            "cursor": "pointer",
            "fontSize": "16px",
            "fontWeight": "700",
            "fontFamily": FONT_DISPLAY,
            "letterSpacing": "0.5px",
            "boxShadow": f"0 0 16px {glow}55",
        },
    )


# ------------------------------------------------------------------
# PAINÉIS ESPECÍFICOS DE CADA MODO
# ------------------------------------------------------------------
def slider_marks(step: int = 25) -> dict:
    """Marcas do slider (0%, 25%, ...) com o texto forçado em preto."""
    return {
        i: {"label": f"{i}%", "style": {"color": "#ABCCDC", "fontWeight": "600"}}
        for i in range(0, 101, step)
    }


def _step_preset_buttons(kind: str, values, color: str):
    return html.Div(
        style={"display": "flex", "flexWrap": "wrap", "gap": "8px", "marginTop": "12px"},
        children=[
            html.Button(f"{p}%", id={"type": f"{kind}-preset-btn", "index": p}, n_clicks=0,
                        style=button_style(color, extra={"flex": "1 0 auto", "minWidth": "55px"}))
            for p in values
        ],
    )


def _section_label(text: str) -> html.H4:
    return html.H4(
        text,
        style={
            "fontFamily": FONT_BODY, "fontWeight": "600", "fontSize": "12px",
            "marginTop": "22px", "marginBottom": "0px", "color": "#FFFFFF",
            "textTransform": "uppercase", "letterSpacing": "1px",
        },
    )


def build_open_loop_panel():
    """Malha aberta: ajuste direto do duty cycle (PWM). Gráfico ocupando
    a maior parte da tela à esquerda + sidebar de controle à direita."""
    color = COLORS["open"]
    pct = control_state["target_pwm_pct"]
    pwm = int(round(pct * 255 / 100))

    return html.Div(
        style={"display": "flex", "gap": "18px", "alignItems": "stretch", "flexWrap": "wrap"},
        children=[
            html.Div(
                dcc.Graph(id="rpm-graph", config={"displayModeBar": False}, style={"height": "100%"}),
                style=panel_style({"flex": "4 1 700px", "minWidth": "480px"}),
            ),
            html.Div(
                style=panel_style({"flex": "1 1 280px", "minWidth": "260px", "borderTop": f"3px solid {color}"}),
                children=[
                    html.H3("Malha Aberta", style={"fontFamily": FONT_DISPLAY, "fontWeight": "600", "fontSize": "17px", "color": "#FFFFFF", "margin": "0 0 4px 0"}),
                    html.P("Ajuste direto do duty cycle (PWM).", style={"fontFamily": FONT_BODY, "fontSize": "12px", "color": "#FFFFFF", "marginTop": "0"}),

                    html.Div(id="open-speed-display", children=f"{pct}%  •  PWM {pwm}/255",
                              style=readout_style(color, {"width": "100%", "textAlign": "center", "marginBottom": "16px"})),

                    dcc.Slider(
                        id="open-slider",
                        min=0, max=100, step=1, value=pct,
                        marks=slider_marks(25),
                        tooltip={"placement": "bottom", "always_visible": False},
                    ),

                    _section_label("Degraus (presets)"),
                    _step_preset_buttons("open", PWM_PRESETS, color),

                    _section_label("Ajuste incremental"),
                    html.Div(
                        style={"display": "flex", "flexDirection": "column", "gap": "10px", "marginTop": "12px"},
                        children=[
                            html.Button("➕ Aumentar 10%", id="open-inc-btn", n_clicks=0, style=button_style(COLORS["success"])),
                            html.Button("➖ Diminuir 10%", id="open-dec-btn", n_clicks=0, style=button_style(COLORS["danger"])),
                            html.Button("⏹ Parar", id="open-stop-btn", n_clicks=0, style=button_style("#3A4152")),
                        ],
                    ),
                ],
            ),
        ],
    )


def build_closed_loop_panel():
    """Malha fechada: a referência ajustada é a velocidade (RPM), e um
    PID interno converte isso em PWM. Mesmo molde da malha aberta, com
    botões extras de onda senoidal/quadrada como referências predefinidas."""
    color = COLORS["closed"]
    pct = control_state["target_rpm_pct"]
    target_rpm = int(round(pct / 100 * REF_RPM_MAX))
    waveform = control_state["waveform"]
    waveform_label = {"sine": "Senoide", "square": "Quadrada"}.get(waveform, "Fixa")

    return html.Div(
        style={"display": "flex", "gap": "18px", "alignItems": "stretch", "flexWrap": "wrap"},
        children=[
            html.Div(
                dcc.Graph(id="rpm-graph", config={"displayModeBar": False}, style={"height": "100%"}),
                style=panel_style({"flex": "4 1 700px", "minWidth": "480px"}),
            ),
            html.Div(
                style=panel_style({"flex": "1 1 280px", "minWidth": "260px", "borderTop": f"3px solid {color}"}),
                children=[
                    html.H3("Malha Fechada", style={"fontFamily": FONT_DISPLAY, "fontWeight": "600", "fontSize": "17px", "color": "#FFFFFF", "margin": "0 0 4px 0"}),
                    html.P("Referência de velocidade (RPM), com PID.", style={"fontFamily": FONT_BODY, "fontSize": "12px", "color": "#FFFFFF", "marginTop": "0"}),

                    html.Div(id="closed-speed-display",
                              children=f"{target_rpm} RPM  •  {waveform_label}",
                              style=readout_style(color, {"width": "100%", "textAlign": "center", "marginBottom": "16px"})),

                    dcc.Slider(
                        id="closed-slider",
                        min=0, max=100, step=1, value=pct,
                        marks=slider_marks(25),
                        tooltip={"placement": "bottom", "always_visible": False},
                    ),

                    _section_label("Degraus (presets)"),
                    _step_preset_buttons("closed", RPM_PRESETS, color),

                    _section_label("Ajuste incremental"),
                    html.Div(
                        style={"display": "flex", "flexDirection": "column", "gap": "10px", "marginTop": "12px"},
                        children=[
                            html.Button("➕ Aumentar 10%", id="closed-inc-btn", n_clicks=0, style=button_style(COLORS["success"])),
                            html.Button("➖ Diminuir 10%", id="closed-dec-btn", n_clicks=0, style=button_style(COLORS["danger"])),
                            html.Button("⏹ Parar", id="closed-stop-btn", n_clicks=0, style=button_style("#3A4152")),
                        ],
                    ),

                    _section_label("Referências predefinidas"),
                    html.Div(
                        style={"display": "flex", "gap": "10px", "marginTop": "12px"},
                        children=[
                            html.Button("∿ Senoide", id="closed-sine-btn", n_clicks=0, style=button_style("#7C3AED")),
                            html.Button("⊓ Quadrada", id="closed-square-btn", n_clicks=0, style=button_style("#DB2777")),
                        ],
                    ),
                ],
            ),
        ],
    )


MODE_BUILDERS = {MODE_OPEN: build_open_loop_panel, MODE_CLOSED: build_closed_loop_panel}


def build_layout() -> html.Div:
    """Monta o layout completo do dashboard."""
    mode = control_state["mode"]
    return html.Div(
        style={
            "fontFamily": FONT_BODY,
            "backgroundColor": COLORS["bg"],
            "color": COLORS["text"],
            "minHeight": "100vh",
            "padding": "24px 32px",
        },
        children=[
            html.Div(
                style={"display": "flex", "justifyContent": "space-between", "alignItems": "center", "flexWrap": "wrap", "gap": "16px", "marginBottom": "8px"},
                children=[
                    html.Div([
                        html.H1("Controle de Ventoinha", style={"fontFamily": FONT_DISPLAY, "fontWeight": "700", "fontSize": "26px", "margin": "0", "letterSpacing": "0.3px"}),
                        html.Div(id="status-indicator", style={"fontFamily": FONT_MONO, "fontSize": "13px", "marginTop": "4px"}),
                    ]),
                    build_power_button(),
                ],
            ),

            # Abas de seleção do tipo de controle
            html.Div(
                style={"display": "flex", "gap": "10px", "margin": "18px 0 20px 0"},
                children=[
                    html.Button(MODE_LABELS[MODE_OPEN], id="mode-open-btn", n_clicks=0,
                                style=tab_style(mode == MODE_OPEN, COLORS["open"])),
                    html.Button(MODE_LABELS[MODE_CLOSED], id="mode-closed-btn", n_clicks=0,
                                style=tab_style(mode == MODE_CLOSED, COLORS["closed"])),
                ],
            ),

            # Conteúdo dinâmico, conforme o modo selecionado — sem
            # limite de largura, ocupando toda a tela disponível
            html.Div(id="mode-container", children=MODE_BUILDERS[mode](),
                      style={"width": "100%"}),

            dcc.Interval(id="graph-interval", interval=UPDATE_INTERVAL_MS, n_intervals=0),
        ],
    )


app.layout = build_layout()


# ------------------------------------------------------------------
# CALLBACKS
# ------------------------------------------------------------------
def _hex_to_rgba(hex_color: str, alpha: float) -> str:
    """Converte uma cor hex (#RRGGBB) para uma string rgba() válida para o
    Plotly, que não aceita hex de 8 dígitos com canal alfa embutido."""
    hex_color = hex_color.lstrip("#")
    r = int(hex_color[0:2], 16)
    g = int(hex_color[2:4], 16)
    b = int(hex_color[4:6], 16)
    return f"rgba({r},{g},{b},{alpha})"


def build_figure(x: list, y: list, accent: str, ref_y: list | None = None) -> go.Figure:
    """Constrói a figura do gráfico de RPM: linha contínua, suavizada
    (spline), sem marcadores, com autoescala em Y, e eixo X em tempo
    relativo (segundos desde o início), começando em zero.

    Se `ref_y` for informado (malha fechada), desenha também uma linha
    tracejada com a referência de velocidade (RPM alvo) que o PID está
    perseguindo, para comparação visual com o RPM medido."""
    traces = [
        go.Scatter(
            x=x,
            y=y,
            mode="lines",
            name="RPM medido",
            line=dict(color=accent, width=2.5, shape="spline", smoothing=0.8),
            fill="tozeroy",
            fillcolor=_hex_to_rgba(accent, 0.08),
        )
    ]

    if ref_y is not None:
        traces.append(
            go.Scatter(
                x=x,
                y=ref_y,
                mode="lines",
                name="Referência (RPM alvo)",
                line=dict(color=COLORS["text"], width=1.5, dash="dash"),
                hoverinfo="skip",
            )
        )

    figure = go.Figure(data=traces)
    figure.update_layout(
        template="plotly_dark",
        paper_bgcolor=COLORS["panel"],
        plot_bgcolor=COLORS["panel"],
        font=dict(family=FONT_MONO, color=COLORS["text_muted"], size=12),
        margin=dict(l=48, r=24, t=20, b=44),
        xaxis_title="Tempo (s)",
        yaxis_title="RPM",
        autosize=True,
        showlegend=ref_y is not None,
        legend=dict(orientation="h", yanchor="bottom", y=1.02, xanchor="right", x=1,
                    font=dict(size=11), bgcolor="rgba(0,0,0,0)"),
        uirevision="constant",
    )
    figure.update_xaxes(showgrid=False, zeroline=False)
    figure.update_yaxes(autorange=True, showgrid=True, gridcolor=COLORS["grid"], zeroline=False)
    return figure


def build_status_indicator() -> html.Span:
    status_color = COLORS["success"] if connection_status["connected"] else COLORS["danger"]
    status_text = f"● {connection_status['message']}"
    return html.Span(status_text, style={"color": status_color})


@app.callback(
    Output("rpm-graph", "figure"),
    Output("status-indicator", "children"),
    Input("graph-interval", "n_intervals"),
)
def update_graph(_):
    with data_lock:
        x = list(timestamps)
        y = list(rpm_values)
        ref = list(reference_values)

    accent = MODE_COLORS[control_state["mode"]]
    ref_to_plot = ref if control_state["mode"] == MODE_CLOSED else None
    return build_figure(x, y, accent, ref_to_plot), build_status_indicator()


# --------------------------------------------------------------
# Abas de modo: troca o painel exibido e realça a aba ativa
# --------------------------------------------------------------
@app.callback(
    Output("mode-container", "children"),
    Output("mode-open-btn", "style"),
    Output("mode-closed-btn", "style"),
    Input("mode-open-btn", "n_clicks"),
    Input("mode-closed-btn", "n_clicks"),
    prevent_initial_call=False,
)
def switch_mode(open_clicks, closed_clicks):
    ctx = dash.callback_context
    mode = control_state["mode"]

    if ctx.triggered:
        trigger_id = ctx.triggered[0]["prop_id"]
        if trigger_id.startswith("mode-open-btn"):
            mode = MODE_OPEN
        elif trigger_id.startswith("mode-closed-btn"):
            mode = MODE_CLOSED

    control_state["mode"] = mode
    reset_pid()
    control_state["waveform"] = None

    return (
        MODE_BUILDERS[mode](),
        tab_style(mode == MODE_OPEN, COLORS["open"]),
        tab_style(mode == MODE_CLOSED, COLORS["closed"]),
    )


# --------------------------------------------------------------
# Botão de liga/desliga (digital, sem relé) — presente em ambos os modos
# --------------------------------------------------------------
@app.callback(
    Output("power-btn", "children"),
    Output("power-btn", "style"),
    Input("power-btn", "n_clicks"),
    prevent_initial_call=True,
)
def toggle_power(n_clicks):
    control_state["power"] = not control_state["power"]
    send_power(control_state["power"])
    btn = build_power_button()
    return btn.children, btn.style


# --------------------------------------------------------------
# Malha aberta: slider + degraus + incrementais
# --------------------------------------------------------------
@app.callback(
    Output("open-slider", "value"),
    Output("open-speed-display", "children"),
    Input("open-slider", "value"),
    Input({"type": "open-preset-btn", "index": dash.ALL}, "n_clicks"),
    Input("open-inc-btn", "n_clicks"),
    Input("open-dec-btn", "n_clicks"),
    Input("open-stop-btn", "n_clicks"),
    State("open-slider", "value"),
    prevent_initial_call=False,
)
def update_open_loop(slider_value, preset_clicks, inc_clicks, dec_clicks, stop_clicks, current_value):
    ctx = dash.callback_context
    current_value = current_value or 0

    if ctx.triggered:
        trigger_id = ctx.triggered[0]["prop_id"]
        if trigger_id.startswith("open-slider"):
            new_value = slider_value
        elif trigger_id.startswith("open-inc-btn"):
            new_value = min(100, current_value + 10)
        elif trigger_id.startswith("open-dec-btn"):
            new_value = max(0, current_value - 10)
        elif trigger_id.startswith("open-stop-btn"):
            new_value = 0
        elif "open-preset-btn" in trigger_id:
            btn_id = json.loads(trigger_id.split(".")[0])
            new_value = btn_id["index"]
        else:
            new_value = current_value
    else:
        new_value = current_value

    control_state["target_pwm_pct"] = new_value
    pwm_value = int(round(new_value * 255 / 100))
    display_text = f"{new_value}%  •  PWM {pwm_value}/255"
    return new_value, display_text


# --------------------------------------------------------------
# Malha fechada: slider + degraus + incrementais + senoide/quadrada
# --------------------------------------------------------------
@app.callback(
    Output("closed-slider", "value"),
    Output("closed-speed-display", "children"),
    Input("closed-slider", "value"),
    Input({"type": "closed-preset-btn", "index": dash.ALL}, "n_clicks"),
    Input("closed-inc-btn", "n_clicks"),
    Input("closed-dec-btn", "n_clicks"),
    Input("closed-stop-btn", "n_clicks"),
    Input("closed-sine-btn", "n_clicks"),
    Input("closed-square-btn", "n_clicks"),
    State("closed-slider", "value"),
    prevent_initial_call=False,
)
def update_closed_loop(slider_value, preset_clicks, inc_clicks, dec_clicks, stop_clicks,
                        sine_clicks, square_clicks, current_value):
    ctx = dash.callback_context
    current_value = current_value or 0
    waveform = control_state["waveform"]

    if ctx.triggered:
        trigger_id = ctx.triggered[0]["prop_id"]
        if trigger_id.startswith("closed-slider"):
            new_value = slider_value
            waveform = None
        elif trigger_id.startswith("closed-inc-btn"):
            new_value = min(100, current_value + 10)
            waveform = None
        elif trigger_id.startswith("closed-dec-btn"):
            new_value = max(0, current_value - 10)
            waveform = None
        elif trigger_id.startswith("closed-stop-btn"):
            new_value = 0
            waveform = None
        elif trigger_id.startswith("closed-sine-btn"):
            new_value = current_value
            waveform = "sine"
            control_state["waveform_start"] = time.time()
        elif trigger_id.startswith("closed-square-btn"):
            new_value = current_value
            waveform = "square"
            control_state["waveform_start"] = time.time()
        elif "closed-preset-btn" in trigger_id:
            btn_id = json.loads(trigger_id.split(".")[0])
            new_value = btn_id["index"]
            waveform = None
        else:
            new_value = current_value
    else:
        new_value = current_value

    control_state["target_rpm_pct"] = new_value
    control_state["waveform"] = waveform

    target_rpm = int(round(new_value / 100 * REF_RPM_MAX))
    waveform_label = {"sine": "Senoide", "square": "Quadrada"}.get(waveform, "Fixa")
    display_text = f"{target_rpm} RPM  •  {waveform_label}"
    return new_value, display_text


if __name__ == "__main__":
    app.run(debug=True, host="127.0.0.1", port=8050)