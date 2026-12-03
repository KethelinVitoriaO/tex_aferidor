#ifndef WEB_CONFIG_H
#define WEB_CONFIG_H

extern float g_pressao_alvo_kpa;
extern float g_margem_kpa;
extern float g_pressao_atual_kpa;
extern float g_pressao_atual_psi;

void web_config_init(void);
int verificar_status_pressao(float pressao_kpa); // -1 = BAIXA, 0 = OK, 1 = ALTA

#endif
