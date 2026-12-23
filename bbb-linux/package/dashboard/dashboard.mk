DASHBOARD_VERSION = 1
DASHBOARD_SITE = $(BR2_EXTERNAL_MOUNTAIN_PATH)/../dashboard
DASHBOARD_SITE_METHOD = local
DASHBOARD_DEPENDENCIES = civetweb cjson sqlite

# -B : un binaire compilé sur le PC a pu être copié avec les sources
define DASHBOARD_BUILD_CMDS
	$(TARGET_MAKE_ENV) $(MAKE) -B -C $(@D) $(TARGET_CONFIGURE_OPTS)
endef

define DASHBOARD_INSTALL_TARGET_CMDS
	$(INSTALL) -D -m 0755 $(@D)/dashboard $(TARGET_DIR)/usr/bin/dashboard
	$(INSTALL) -D -m 0644 $(@D)/www/index.html $(TARGET_DIR)/usr/share/dashboard/index.html
endef

$(eval $(generic-package))
