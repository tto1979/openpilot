"""TOP: save what raylib has drawn this frame. raylib draws on the CPU, its screen's rows are bottom up."""
import numpy as np
import raylib_nb as rl


def save_screen(path: str) -> None:
  screen = np.ascontiguousarray(rl.cpu.screen()[::-1])
  image = rl.Image(screen, screen.shape[1], screen.shape[0], 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8A8)
  rl.export_image(image, path)
