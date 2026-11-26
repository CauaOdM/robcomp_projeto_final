"""Entrada compativel da missao 4; logica compartilhada em missao_conhecida."""

from projeto_final.missao_conhecida import MissaoConhecida, executar_missao


class Missao4(MissaoConhecida):
    def __init__(self):
        super().__init__(modo='completa')


def main(args=None):
    executar_missao('completa', args=args)


if __name__ == '__main__':
    main()
