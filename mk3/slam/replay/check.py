"""Browser regression on the produced, fully standalone replay."""
import argparse
from pathlib import Path
from playwright.sync_api import sync_playwright


def validate(movie, output):
    output.mkdir(exist_ok=True, parents=True)
    with sync_playwright() as pw:
        browser = pw.chromium.launch(executable_path='/usr/bin/chromium', args=['--no-sandbox','--disable-dev-shm-usage'])
        for width, h in [(1366, 1050), (375, 812)]:
            p = browser.new_page(viewport=dict(width=width, height=h), offline=True)
            errors = []
            p.on('pageerror', lambda e: errors.append(str(e)))
            p.set_content(movie.read_text(encoding='utf-8'))
            p.wait_for_selector('#tabs button')
            assert p.locator('#tabs button').count() == 7
            p.screenshot(path=str(output/('lidar-'+str(width)+'.png')),full_page=True)
            assert p.locator('#cases .row').count() == 6
            assert p.locator('#timeline').input_value() == '1249'
            for i, t in enumerate([1249,813,1249,47,123,130,131]):
                p.locator('#tabs button').nth(i).click()
                timeline = p.locator('#timeline')
                assert int(timeline.input_value()) == t
                assert p.evaluate('document.documentElement.scrollWidth <= window.innerWidth')
                timeline.press('Home')
                assert p.locator('#distance').text_content() == '—'
                timeline.press('End')
                assert p.locator('#distance').text_content() != '—'
                p.locator('#jump').click()
                assert int(timeline.input_value()) == t
            assert p.locator('#command').text_content() == '0,495'
            timeline.press('ArrowRight')
            assert p.locator('#command').text_content() == '0,000'
            timeline.press('Home')
            p.select_option('#rate','10')
            p.locator('#play').click()
            from playwright.sync_api import expect
            expect(p.locator('#time')).not_to_have_text('0,0 / 17,9 s', timeout=8000)
            assert int(timeline.input_value()) > 0
            p.locator('#jump').click()
            assert p.locator('#play').text_content() == 'Lecture'
            assert not errors, errors
            print('ok',width,'7 trials, key events, timeline, transport')
            p.close()
        browser.close()


if __name__ == '__main__':
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('page', type=Path)
    args.add_argument('out', type=Path)
    a = args.parse_args()
    validate(a.page, a.out)
