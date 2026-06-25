#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>
#include <stdlib.h>

// Registra este arquivo no sistema de Logs do Zephyr com a etiqueta "sensor_app".
// Permite usar LOG_INF() em vez de printk() para ter mensagens com timestamp e origem.
LOG_MODULE_REGISTER(sensor_app, LOG_LEVEL_INF);

// ==== Mapa de Endereços do Hardware (I2C) ====
#define MMA8451Q_I2C_ADDR    0x1D       // Endereço I2C do sensor no barramento
#define MMA8451Q_CTRL_REG1   0x2A       // Registrador de controle 1 (liga/desliga e taxa)
#define MMA8451Q_ACTIVE_BIT  0x01       // Bit 0 em nível ALTO liga o sensor
#define MMA8451Q_ODR         (0x4 << 3) // Output Data Rate (Taxa de atualização) configurada nos bits 5:3

// ==== Configurações do Sistema Operacional (RTOS) ====
#define STACK_SIZE 1024
#define ACQ_PRIORITY 5   // Prioridade MAIOR (número menor) para não perder leituras do hardware
#define COMM_PRIORITY 7  // Prioridade MENOR para a impressão na tela

// ==== Ponteiros para o Hardware (via Device Tree) ====
static const struct device *const accel = DEVICE_DT_GET(DT_ALIAS(accel0));
static const struct device *const i2c_dev = DEVICE_DT_GET(DT_NODELABEL(i2c0));

// ==== Estruturas de Dados e Comunicação ====
// O "envelope" que vai viajar de uma thread para a outra
struct sensor_data {
    int64_t timestamp;      // Momento exato em que a leitura foi feita
    struct sensor_value ax; // Eixo X
    struct sensor_value ay; // Eixo Y
    struct sensor_value az; // Eixo Z
};

// Fila de Mensagens (Message Queue): Um duto seguro para passar os dados.
// Comporta até 50 "envelopes" (struct sensor_data).
K_MSGQ_DEFINE(sensor_msgq, sizeof(struct sensor_data), 50, 4);

// ==== Configuração Bare-Metal (Baixo Nível) ====
// Escreve diretamente nos registradores via I2C para forçar a configuração do sensor
void mma8451q_configurar_odr(void)
{
    uint8_t buf[2];
    int ret;

    // 1. Coloca o sensor em Standby (bit ativo = 0) para permitir mudanças
    buf[0] = MMA8451Q_CTRL_REG1;
    buf[1] = 0x00;
    ret = i2c_write(i2c_dev, buf, 2, MMA8451Q_I2C_ADDR);
    if (ret) return;

    // 2. Configura a nova taxa de amostragem (ODR) continuado em Standby
    buf[0] = MMA8451Q_CTRL_REG1;
    buf[1] = MMA8451Q_ODR;
    ret = i2c_write(i2c_dev, buf, 2, MMA8451Q_I2C_ADDR);
    if (ret) return;

    // 3. Ativa o sensor mantendo a taxa configurada (ODR | 1)
    buf[0] = MMA8451Q_CTRL_REG1;
    buf[1] = MMA8451Q_ODR | MMA8451Q_ACTIVE_BIT;
    i2c_write(i2c_dev, buf, 2, MMA8451Q_I2C_ADDR);
}

// ==== Parâmetros do Filtro FIR (Média Móvel) ====
#define FIR_TAPS 8 // O filtro vai fazer a média das últimas 8 amostras
static int64_t buffer_x[FIR_TAPS] = {0};
static int64_t buffer_y[FIR_TAPS] = {0};
static int64_t buffer_z[FIR_TAPS] = {0};
static int fir_index = 0; // Aponta para a posição atual no vetor circular

// ==== Funções Auxiliares de Matemática ====
// Evita o uso de "float". Transforma a struct de sensor em um número inteiro gigante (micro-unidades)
int64_t sv_to_micro(struct sensor_value *sv) {
    return (int64_t)sv->val1 * 1000000LL + (int64_t)sv->val2;
}

// Faz o caminho reverso: transforma o inteiro gigante de volta para a struct do Zephyr
void micro_to_sv(int64_t val, struct sensor_value *sv) {
    sv->val1 = (int32_t)(val / 1000000LL);
    sv->val2 = (int32_t)(val % 1000000LL);
}

// ==== THREAD 1: Aquisição e Processamento (O Peão de Fábrica) ====
// Responsável por ler o sensor rápido, aplicar o filtro matemático e despachar o dado
void acq_thread(void)
{
    struct sensor_data current_data;
    int ret;

    k_msleep(500); // Dá um tempo para o sistema estabilizar
    printk("Iniciando Thread de Aquisição com Filtro FIR (Inteiros)...\n");

    while (1) {
        // Puxa os dados físicos do acelerômetro
        ret = sensor_sample_fetch(accel);
        if (ret) {
            k_msleep(20);
            continue; // Se falhar, tenta de novo na próxima iteração
        }

        // Registra o tempo exato em que a amostra foi colhida
        current_data.timestamp = k_uptime_get();

        // Extrai os valores crus (sujos de ruído)
        struct sensor_value raw_x, raw_y, raw_z;
        sensor_channel_get(accel, SENSOR_CHAN_ACCEL_X, &raw_x);
        sensor_channel_get(accel, SENSOR_CHAN_ACCEL_Y, &raw_y);
        sensor_channel_get(accel, SENSOR_CHAN_ACCEL_Z, &raw_z);

        // --- INÍCIO DO FILTRO FIR ---
        // 1. Guarda os valores recém-lidos (convertidos para inteiro) no histórico
        buffer_x[fir_index] = sv_to_micro(&raw_x);
        buffer_y[fir_index] = sv_to_micro(&raw_y);
        buffer_z[fir_index] = sv_to_micro(&raw_z);
        
        // 2. Avança o índice (quando chegar no 8, volta pro 0 - Vetor Circular)
        fir_index = (fir_index + 1) % FIR_TAPS;

        // 3. Soma as últimas 8 amostras
        int64_t fir_out_x = 0, fir_out_y = 0, fir_out_z = 0;
        for (int k = 0; k < FIR_TAPS; k++) {
            fir_out_x += buffer_x[k];
            fir_out_y += buffer_y[k];
            fir_out_z += buffer_z[k];
        }

        // 4. Divide por 8 para obter a média suavizada
        fir_out_x /= FIR_TAPS;
        fir_out_y /= FIR_TAPS;
        fir_out_z /= FIR_TAPS;
        // --- FIM DO FILTRO FIR ---

        // Empacota o resultado filtrado de volta no formato do Zephyr
        micro_to_sv(fir_out_x, &current_data.ax);
        micro_to_sv(fir_out_y, &current_data.ay);
        micro_to_sv(fir_out_z, &current_data.az);

        // Joga o pacote pronto na Fila de Mensagens sem travar a thread (K_NO_WAIT)
        k_msgq_put(&sensor_msgq, &current_data, K_NO_WAIT);

        // Dorme por 20ms (O que dá uma taxa teórica de leitura de 50Hz)
        k_msleep(20); 
    }
}

// ==== THREAD 2: Comunicação (O Jornalista) ====
// Responsável unicamente por pegar os dados prontos e imprimir na tela
void comm_thread(void)
{
    struct sensor_data received_data;
    int64_t t_ant = 0; // Guarda o tempo da última mensagem recebida

    k_msleep(500);
    LOG_INF("Iniciando Thread de Comunicação com Logging...");

    while (1) {
        // A thread fica travada/dormindo (K_FOREVER) ATÉ que chegue algo na Fila de Mensagens
        if (k_msgq_get(&sensor_msgq, &received_data, K_FOREVER) == 0) {
            
            // Calcula o Delta T (quanto tempo passou desde a última leitura real)
            int64_t delta_t = received_data.timestamp - t_ant;
            t_ant = received_data.timestamp;

            // Imprime os valores formatados. 
            // O %lld é para inteiros de 64 bits. O %06d garante 6 casas decimais após o ponto.
            LOG_INF("T=%lld ms | ΔT=%3lld ms | X=%d.%06d | Y=%d.%06d | Z=%d.%06d",
                   received_data.timestamp,
                   delta_t,
                   received_data.ax.val1, abs(received_data.ax.val2),
                   received_data.ay.val1, abs(received_data.ay.val2),
                   received_data.az.val1, abs(received_data.az.val2));
        }
    }
}

// ==== Criação e Boot das Threads ====
// O Sistema Operacional aloca a memória e dá o "Play" sozinho nessas funções
K_THREAD_DEFINE(acq_tid, STACK_SIZE, acq_thread, NULL, NULL, NULL, ACQ_PRIORITY, 0, 0);
K_THREAD_DEFINE(comm_tid, STACK_SIZE, comm_thread, NULL, NULL, NULL, COMM_PRIORITY, 0, 0);

// ==== Main (Função Principal) ====
void main(void)
{
    // Verifica se os dispositivos existem fisicamente antes de tentar usá-los
    if (!device_is_ready(accel) || !device_is_ready(i2c_dev)) {
        return; // Aborta se o hardware não estiver conectado
    }

    // Configura os registradores do sensor via I2C
    mma8451q_configurar_odr();

    // O Main não tem mais obrigações, entra em suspensão profunda 
    // deixando as Threads cuidarem do sistema.
    while(1) {
        k_sleep(K_FOREVER);
    }
}