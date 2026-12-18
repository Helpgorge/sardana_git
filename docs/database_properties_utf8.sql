-- UTF-8 for native Tango property values and their history.
-- The standard Tango schema uses nullable TEXT for these four value columns.
-- Run once against MariaDB using an account with ALTER permission on tango.*.
ALTER TABLE tango.property MODIFY COLUMN value TEXT CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL;
ALTER TABLE tango.property_hist MODIFY COLUMN value TEXT CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL;
ALTER TABLE tango.property_device MODIFY COLUMN value TEXT CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL;
ALTER TABLE tango.property_device_hist MODIFY COLUMN value TEXT CHARACTER SET utf8mb4 COLLATE utf8mb4_unicode_ci NULL;
