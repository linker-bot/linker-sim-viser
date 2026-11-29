"""Exercise the installed wheel with a real browser and the bundled episode."""
from playwright.sync_api import sync_playwright


def main():
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(args=["--use-gl=angle", "--use-angle=swiftshader",
                                                   "--enable-unsafe-swiftshader"])
        page = browser.new_page()
        page.goto("http://127.0.0.1:8080", wait_until="domcontentloaded")
        play = page.get_by_role("button", name="Play", exact=True)
        play.wait_for(timeout=90000)
        page.locator("canvas").first.wait_for()
        play.click()
        # The disabled time field is updated from the server on each frame.
        page.wait_for_function(r"""() => [...document.querySelectorAll('input,textarea')].some(
            field => /\([1-9]\d*\/120\)/.test(field.value))""", timeout=45000)
        browser.close()


if __name__ == "__main__":
    main()
