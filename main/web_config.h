#ifndef WEB_CONFIG_H
#define WEB_CONFIG_H

/* Variáveis compartilhadas com main.c:
 *  - g_pressao_alvo_kpa / g_margem_kpa: pressão ideal e tolerância (kPa), salvas na NVS
 *  - g_pressao_atual_*: última leitura, atualizada pelo laço principal
 */
extern float g_pressao_alvo_kpa;
extern float g_margem_kpa;
extern float g_pressao_atual_kpa;
extern float g_pressao_atual_psi;

void web_config_init(void);
int verificar_status_pressao(float pressao_kpa); /* -1 = BAIXA, 0 = OK, 1 = ALTA */

#endif
