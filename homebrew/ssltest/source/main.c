// Diagnose why the ssl service cannot register the device client
// certificate: each step of the chain with its result code.
#include <stdio.h>
#include <string.h>
#include <switch.h>

static void show(const char *what, Result rc) {
    printf("%-44s rc=0x%x (%04u-%04u)\n", what, rc, 2000 + R_MODULE(rc), R_DESCRIPTION(rc));
    consoleUpdate(NULL);
}

int main(int argc, char **argv) {
    consoleInit(NULL);
    printf("switch-lle SSL diagnostics\n\n");
    consoleUpdate(NULL);

    Result rc = setcalInitialize();
    show("setcalInitialize", rc);
    if (R_SUCCEEDED(rc)) {
        static SetCalSslCertificate cert;
        static SetCalSslKey key;
        rc = setcalGetSslCertificate(&cert);
        show("setcalGetSslCertificate", rc);
        if (R_SUCCEEDED(rc))
            printf("   cert size %u, first bytes %02x %02x %02x %02x\n", cert.size, cert.cert[0], cert.cert[1], cert.cert[2], cert.cert[3]);
        rc = setcalGetSslKey(&key);
        show("setcalGetSslKey", rc);
        if (R_SUCCEEDED(rc))
            printf("   key size %u, generation %u\n", key.size, key.generation);
        setcalExit();
    }

    rc = sslInitialize(3);
    show("sslInitialize", rc);
    if (R_SUCCEEDED(rc)) {
        SslContext ctx;
        rc = sslCreateContext(&ctx, SslVersion_Auto);
        show("sslCreateContext", rc);
        if (R_SUCCEEDED(rc)) {
            u64 id = 0;
            rc = sslContextRegisterInternalPki(&ctx, SslInternalPki_DeviceClientCertDefault, &id);
            show("RegisterInternalPki(DeviceClientCertDefault)", rc);
            sslContextClose(&ctx);
        }
        sslExit();
    }
    printf("\ndone. press + to exit\n");
    consoleUpdate(NULL);

    padConfigureInput(1, HidNpadStyleSet_NpadStandard);
    PadState pad;
    padInitializeDefault(&pad);
    while (appletMainLoop()) {
        padUpdate(&pad);
        if (padGetButtonsDown(&pad) & HidNpadButton_Plus)
            break;
        consoleUpdate(NULL);
    }
    consoleExit(NULL);
    return 0;
}
