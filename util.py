import numpy as np
import os

class Mapa:
    def __init__(self, linhas=30, colunas=7):
        """
        Inicializa a grade com as dimensões especificadas e posiciona o carro.
        """
        self.linhas = linhas
        self.colunas = colunas
        # np.random.seed(0) # !!! Remova o comentário para sempre gerar o mesmo mapa !!! 
        self.grade = np.random.choice([0, 1], size=(linhas, colunas), p=[0.9, 0.1]) * 2
        self.grade[-2:, :] = 0  # A última linha deve ser livre
        self.grade_init = self.grade.copy()

        self.posicao = (self.linhas - 1, 3)
        self.atualizar_posicao(self.posicao)

    def atualizar_posicao(self, nova_posicao):
        """
        Atualiza a posição do carro na grade.
        Levanta exceções se o movimento for inválido.
        """
        # Verifica se a nova posição está dentro dos limites
        if (nova_posicao[0] < 0 or nova_posicao[0] >= self.linhas or 
            nova_posicao[1] < 0 or nova_posicao[1] >= self.colunas):
            raise ValueError("GAME OVER! Movimento inválido: posição fora dos limites do mapa.")
        
        # Verifica se há obstáculo na posição original
        if self.grade_init[nova_posicao] == 2:
            raise ValueError("GAME OVER! Movimento inválido: encontrou um obstáculo.")
        
        # Limpa a posição antiga do carro
        self.grade = self.grade_init.copy()
        # Atualiza para a nova posição
        self.grade[nova_posicao] = 1
        self.posicao = nova_posicao

    def mostrar(self):
        """
        Exibe a grade atual no terminal usando strings.
        """
        # Limpa o terminal (funciona no Windows, Linux e macOS)
        os.system('cls' if os.name == 'nt' else 'clear')
        
        # Mapa de Símbolos
        simbolos = {
            0: '  ',   # Espaço livre
            1: '🚗',   # Carro
            2: '██'    # Obstáculo/parede
        }
        
        # Alternativa com caracteres ASCII se os emojis não funcionarem
        # simbolos = {
        #     0: '  ',   # Espaço livre
        #     1: 'C ',   # Carro
        #     2: '##'    # Obstáculo/parede
        # }
        
        print("┌" + "─" * (self.colunas * 2) + "┐")
        
        for linha in self.grade:
            linha_str = "│"
            for celula in linha:
                linha_str += simbolos[celula]
            linha_str += "│"
            print(linha_str)
        
        print("└" + "─" * (self.colunas * 2) + "┘")
        print(f"Posição do carro: linha {self.posicao[0]}, coluna {self.posicao[1]}")

def main():
    grid = Mapa()
    grid.mostrar()

if __name__=="__main__":
    main()