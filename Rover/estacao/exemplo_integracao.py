"""Gera itens de estação para QGC e MAVLink 2. Não abre conexão com o rover."""
import argparse
import json
from decimal import Decimal
from pathlib import Path


def item(numero, acao, valor):
    """Cria um SimpleItem do perfil de estação do Rover."""
    if type(numero) is not int or numero < 1:
        raise ValueError("doJumpId deve ser inteiro positivo")
    if type(acao) is not int or acao not in (42, 43, 44, 45):
        raise ValueError("Ação inválida")
    if type(valor) not in (int, float, Decimal):
        raise ValueError("O valor deve ser numérico")
    v = Decimal(str(valor))
    minimo, maximo = {42: (-1, 2048), 43: (-1, 2048),
                      44: (1, 65504), 45: (1, 100)}[acao]
    if not v.is_finite() or not minimo <= v <= maximo:
        raise ValueError("Valor fora da faixa da ação")
    if v != v.quantize(Decimal("0.01" if acao == 45 else "1")):
        raise ValueError("Informe um inteiro ou tensão com até duas casas")
    return {"type": "SimpleItem", "doJumpId": numero, "frame": 2,
            "command": 42702, "autoContinue": True,
            "params": [acao, 0, float(v) if acao == 45 else int(v), 716, 0, 0, 0]}


def ciclo(inicio, estacao=-1, *, segundos=None, volts=None):
    """Devolve os três itens para uma lista de missão já ordenada."""
    if (segundos is None) == (volts is None):
        raise ValueError("Escolha exatamente um critério de recarga")
    carga = (44, segundos) if segundos is not None else (45, volts)
    return [item(inicio, 42, estacao), item(inicio + 1, *carga),
            item(inicio + 2, 43, estacao)]


def pacote(sysid, compid, seq, linha):
    """Codifica somente um item de estação. O chamador gerencia o upload."""
    from pymavlink.dialects.v20 import ardupilotmega as mav
    if type(seq) is not int or not 1 <= seq <= 65535:
        raise ValueError("Reserve a sequência zero para HOME")
    p = linha["params"]
    esperado = item(linha["doJumpId"], p[0], p[2])
    if any(linha.get(k) != v for k, v in esperado.items()):
        raise ValueError("Item incompatível com o perfil da estação")
    return mav.MAVLink_mission_item_int_message(
        sysid, compid, seq, mav.MAV_FRAME_MISSION, mav.MAV_CMD_NAV_SCRIPT_TIME,
        0, 1, *p, mav.MAV_MISSION_TYPE_MISSION)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("saida", type=Path, help="Novo arquivo .plan para revisão no QGC")
    parser.add_argument("--estacao", type=int, default=-1)
    grupo = parser.add_mutually_exclusive_group(required=True)
    grupo.add_argument("--segundos", type=int)
    grupo.add_argument("--volts", type=Decimal)
    args = parser.parse_args()
    modelo = Path(__file__).with_name("ciclo_tempo.plan")
    plano = json.loads(modelo.read_text(encoding="utf-8"))
    plano["mission"]["items"] = ciclo(1, args.estacao, segundos=args.segundos, volts=args.volts)
    with args.saida.open("x", encoding="utf-8") as arquivo:
        json.dump(plano, arquivo, ensure_ascii=False, indent=2, allow_nan=False)
        arquivo.write("\n")
    print("Plano criado localmente. Confira HOME, estação e percurso antes do envio.")


if __name__ == "__main__":
    main()
