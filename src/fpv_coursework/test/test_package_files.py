from fpv_coursework import package_files
from fpv_coursework.package_files import PackageFiles


def test_settings_is_in_package_config(monkeypatch):
    monkeypatch.setattr(package_files, 'get_package_share_directory',
                        lambda name: f'/share/{name}')
    assert PackageFiles.settings() == '/share/fpv_coursework/config/settings.json'
