# project_gh

Controle de um braço robótico de 4 servos (base, ombro, cotovelo e garra) em Python.
Você diz o ponto `(x, y, z)` em milímetros e o programa calcula o ângulo de cada servo
(cinemática inversa) e move as juntas de forma suave.

Roda sem hardware nenhum, no modo simulado, e numa Raspberry Pi com uma placa PCA9685
quando o braço estiver montado.

## Equipe

| Nome | Papel | Contato |
|---|---|---|
| Genilson Silva de Araújo Júnior | Desenvolvimento | [GitHub](https://github.com/GenilsonJrs) |

## Hardware

| Peça | Exemplo |
|---|---|
| Controlador | Raspberry Pi (qualquer modelo com I²C) |
| Placa de PWM | PCA9685, 16 canais, endereço `0x40` |
| Servos | 3× MG996R (base, ombro, cotovelo) e 1× SG90 (garra) |
| Fonte | 5 V / 3 A para os servos, separada da Raspberry |

### Ligações

| Servo | Canal da PCA9685 |
|---|---|
| Base | 0 |
| Ombro | 1 |
| Cotovelo | 2 |
| Garra | 3 |

A PCA9685 vai no I²C da Raspberry: `SDA → GPIO2`, `SCL → GPIO3`, `VCC → 3,3 V`, `GND → GND`.
O `V+` da placa recebe a fonte de 5 V dos servos. Os GNDs da fonte e da Raspberry precisam
estar ligados entre si.

## Estrutura

```
project_gh/
├── config/
│   └── arm.json          medidas do braço, canais e limites de cada servo
├── src/robotic_arm/
│   ├── __main__.py       linha de comando
│   ├── arm.py            RoboticArm: posição inicial, movimento suave, garra
│   ├── config.py         leitura do arm.json
│   ├── drivers.py        saída PWM: simulada ou PCA9685
│   ├── kinematics.py     cinemática direta e inversa
│   └── servo.py          conversão de ângulo para largura de pulso
├── tests/
└── pyproject.toml
```

## Instalação

Requer Python 3.10 ou mais novo.

```bash
python -m venv .venv
source .venv/bin/activate        # no Windows: .venv\Scripts\activate
pip install -e ".[dev]"
```

Na Raspberry Pi, com o braço ligado, instale também o extra de hardware:

```bash
pip install -e ".[hardware]"
```

## Uso

```bash
robotic-arm demo                 # pega um objeto à direita e coloca à esquerda
robotic-arm home                 # posição inicial
robotic-arm move 100 150 60      # leva a ponta da garra até x=100, y=150, z=60 mm
robotic-arm gripper close        # fecha a garra
robotic-arm -v demo              # mostra cada pulso enviado aos servos
```

Sem instalar, o mesmo funciona com `PYTHONPATH=src python -m robotic_arm demo`.

Para usar o braço de verdade, troque o driver em `config/arm.json`:

```json
"driver": { "type": "pca9685", "frequency_hz": 50, "i2c_bus": 1, "address": 64 }
```

### Usando como biblioteca

```python
from robotic_arm import ArmConfig, Point, RoboticArm

with RoboticArm(ArmConfig.load("config/arm.json")) as arm:
    arm.home()
    arm.open_gripper()
    arm.move_to(Point(120, 120, 20))
    arm.close_gripper()
```

## Configuração

Tudo o que depende do braço montado fica em `config/arm.json`:

| Campo | O que é |
|---|---|
| `links` | altura da base, comprimento do braço e do antebraço, em mm |
| `joints.*.channel` | canal da PCA9685 em que o servo está ligado |
| `joints.*.min_angle` / `max_angle` | limites mecânicos; comandos fora deles são recusados |
| `joints.*.home` | ângulo na posição inicial |
| `joints.*.offset` / `direction` | como o ângulo da junta vira ângulo do servo: `servo = offset + direction × junta` |
| `gripper` | ângulos da garra aberta e fechada |
| `motion` | tamanho de cada passo (graus) e pausa entre passos (segundos) |

## Como funciona

**Sistema de coordenadas.** A origem fica no centro da base, no chão. O eixo `x` aponta para
a direita, o `y` para a frente e o `z` para cima.

**Cinemática inversa.** O ângulo da base sai direto de `atan2(y, x)`. Com isso o problema vira
um braço de dois segmentos num plano vertical: a distância horizontal até o ponto e a altura
dele acima do ombro. O cotovelo vem da lei dos cossenos e o ombro do ângulo até o ponto,
corrigido pela dobra do cotovelo. O programa usa a solução de cotovelo para cima.

**Movimento suave.** Em vez de mandar o servo direto para o ângulo final, o movimento é
dividido em passos de no máximo `step_deg` graus, com todas as juntas chegando juntas.
Isso evita trancos, que derrubam objetos e forçam a fonte.

**Segurança.** Todos os ângulos são conferidos contra os limites antes de qualquer servo se
mexer: se um deles for inválido, o braço inteiro fica parado.

## Testes

```bash
pytest
```

Os testes usam o driver simulado, então rodam em qualquer computador.
