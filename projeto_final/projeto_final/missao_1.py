"""Entrada compativel da missao 1; logica compartilhada em missao_conhecida."""

from projeto_final.missao_conhecida import MissaoConhecida, executar_missao


class Missao1(MissaoConhecida):
    def __init__(self):
        super().__init__(modo='navegacao')


def main(args=None):
    executar_missao('navegacao', args=args)


if __name__ == '__main__':
    main()
