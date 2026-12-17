import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_OUTPUT = REPO_ROOT / "calibration" / "checkerboard_9x6_18mm.pdf"


def make_checkerboard(cols, rows, square_mm, output_path):
    squares_x = cols + 1
    squares_y = rows + 1
    board_width = squares_x * square_mm
    board_height = squares_y * square_mm
    page_width = 210.0
    page_height = 297.0
    if board_width > page_width - 20.0 or board_height > page_height - 20.0:
        raise ValueError("el tablero no cabe en A4 con margen de 10 mm")
    x0 = (page_width - board_width) / 2.0
    y0 = (page_height - board_height) / 2.0

    fig = plt.figure(figsize=(page_width / 25.4, page_height / 25.4), facecolor="white")
    axis = fig.add_axes([0.0, 0.0, 1.0, 1.0])
    axis.set_xlim(0.0, page_width)
    axis.set_ylim(0.0, page_height)
    axis.set_aspect("equal")
    axis.axis("off")
    axis.add_patch(
        Rectangle((x0, y0), board_width, board_height, facecolor="white", edgecolor="black", linewidth=0.8)
    )
    for row in range(squares_y):
        for col in range(squares_x):
            if (row + col) % 2 == 0:
                axis.add_patch(
                    Rectangle(
                        (x0 + col * square_mm, y0 + row * square_mm),
                        square_mm,
                        square_mm,
                        facecolor="black",
                        edgecolor="black",
                        linewidth=0.0,
                    )
                )

    output_path = Path(output_path).expanduser().resolve()
    output_path.parent.mkdir(parents=True, exist_ok=True)
    if output_path.suffix.lower() == ".pdf":
        fig.savefig(output_path, format="pdf")
    elif output_path.suffix.lower() == ".png":
        fig.savefig(output_path, format="png", dpi=300, facecolor="white")
    else:
        raise ValueError("la salida debe ser .pdf o .png")
    plt.close(fig)
    print(f"tablero: {output_path}")
    print(f"patron inner corners: {cols}x{rows} | cuadros: {squares_x}x{squares_y}")
    print(f"tamano de cuadro: {square_mm} mm")
    print("imprimir al 100 % de escala y medir un cuadro para confirmar")


def main():
    parser = argparse.ArgumentParser(description="Genera un tablero de ajedrez para calibracion")
    parser.add_argument("--cols", type=int, default=9, help="esquinas interiores horizontales")
    parser.add_argument("--rows", type=int, default=6, help="esquinas interiores verticales")
    parser.add_argument("--square-mm", type=float, default=18.0, help="lado del cuadro en mm")
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    args = parser.parse_args()
    try:
        make_checkerboard(args.cols, args.rows, args.square_mm, args.output)
    except Exception as exc:
        raise SystemExit(f"Error: {exc}")


if __name__ == "__main__":
    main()
