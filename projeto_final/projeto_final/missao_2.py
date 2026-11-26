"""Entrada compativel da missao 2; logica compartilhada em missao_conhecida."""

from projeto_final.missao_conhecida import MissaoConhecida, executar_missao


class Missao2(MissaoConhecida):
    def __init__(self):
        super().__init__(modo='coleta')


def main(args=None):
    executar_missao('coleta', args=args)


if __name__ == '__main__':
    main()
